/*
 * rshell: a way into a running phone over its network, for looking around while there is no ssh
 * (the package manager's OpenSSH needs a JB=1 image). Only with boot-arg rshell=1; otherwise it
 * leaves at once. It listens on TCP port 2323 and serves one connection at a time:
 *
 *   each line it reads is one command, split into words at blanks ('...' and "..." keep blanks);
 *   "ls DIR" and "cat FILE" are done here (iOS's own root has no ls or cat); "exit" ends the
 *   connection; anything else is a program with its arguments, started as it is (there is no
 *   shell: no pipes, no redirection, no variables), its standard output and error sent back as
 *   they come, then "[exit N]" or "[signal N]". A program still running after 60 s is killed.
 *   After every command: the prompt "rshell$ ".
 *
 * There is no password: it is for a phone on a network of one's own (a hotspot), with the
 * boot-arg that says so. tools: scratch/rsh.py on the computer is a client.
 */
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include <mach/mach.h>
#include <mach/mach_host.h>
#include <mach/mach_error.h>
#include <mach_debug/mach_debug.h>
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>

static size_t do_put(int fd, const char *path, const char *size_text, const char *pending, size_t pending_size);

extern char **environ;
extern int proc_kmsgbuf(void *buffer, uint32_t buffersize);  /* libproc (libSystem); the iOS SDK has no libproc.h */
extern int reboot(int howto);                                   /* sys/reboot.h; RB_AUTOBOOT = 0 */

#define PORT            2323
#define LINE_MAX_       2048
#define WORDS_MAX       64
#define RUN_SECONDS     60

static void
say(int fd, const char *text, size_t length)
{
	while (length > 0) {
		ssize_t n = write(fd, text, length);

		if (n <= 0) {
			return;
		}
		text += n;
		length -= (size_t)n;
	}
}

static void
says(int fd, const char *text)
{
	say(fd, text, strlen(text));
}

static int
words(char *line, char **word)
{
	int count = 0;
	char *in = line, *out = line;

	while (*in != 0 && count < WORDS_MAX - 1) {
		char quote = 0;

		while (*in == ' ' || *in == '\t') {
			in++;
		}
		if (*in == 0) {
			break;
		}
		word[count++] = out;
		while (*in != 0 && (quote != 0 || (*in != ' ' && *in != '\t'))) {
			if (quote == 0 && (*in == '\'' || *in == '"')) {
				quote = *in++;
			} else if (quote != 0 && *in == quote) {
				quote = 0;
				in++;
			} else {
				*out++ = *in++;
			}
		}
		if (*in != 0) {
			in++;
		}
		*out++ = 0;
	}
	word[count] = NULL;
	return count;
}

static void
do_ls(int fd, const char *path)
{
	DIR *dir = opendir(path);
	struct dirent *entry;
	char line[1200], full[1024];
	struct stat st;

	if (dir == NULL) {
		snprintf(line, sizeof(line), "ls: %s: %s\n", path, strerror(errno));
		says(fd, line);
		return;
	}
	while ((entry = readdir(dir)) != NULL) {
		snprintf(full, sizeof(full), "%s/%s", path, entry->d_name);
		if (lstat(full, &st) != 0) {
			snprintf(line, sizeof(line), "?          %s\n", entry->d_name);
		} else {
			snprintf(line, sizeof(line), "%06o %10lld  %s%s\n", (unsigned)st.st_mode, (long long)st.st_size, entry->d_name,
			    S_ISDIR(st.st_mode) ? "/" : "");
		}
		says(fd, line);
	}
	closedir(dir);
}

static void
do_cat(int fd, const char *path)
{
	char buffer[4096];
	ssize_t n;
	int in = open(path, O_RDONLY);

	if (in < 0) {
		snprintf(buffer, sizeof(buffer), "cat: %s: %s\n", path, strerror(errno));
		says(fd, buffer);
		return;
	}
	while ((n = read(in, buffer, sizeof(buffer))) > 0) {
		say(fd, buffer, (size_t)n);
	}
	close(in);
}

/* "dmesg": the kernel's message buffer (sysctl kern.msgbuf), with the os_log of the jobs build.sh OSLOG= names */
static void
do_dmesg(int fd)
{
	/* (kern.msgbuf is the buffer's size; the text comes through libproc, as macOS's dmesg has it) */
	const size_t size = 1024 * 1024;
	char *buffer = malloc(size);
	int length;

	if (buffer == NULL) {
		return;
	}
	length = proc_kmsgbuf(buffer, (uint32_t)size);
	if (length > 0) {
		for (int i = 0; i < length; i++) {      /* (NULs where it has not been written) */
			if (buffer[i] == 0) {
				buffer[i] = '\n';
			}
		}
		say(fd, buffer, (size_t)length);
	} else {
		says(fd, "dmesg: proc_kmsgbuf: nothing\n");
	}
	free(buffer);
}

/* "sysctl NAME ...": a number (32- or 64-bit) or a string */
static void
do_sysctl(int fd, int count, char **word)
{
	char value[1024], line[1200];

	for (int i = 1; i < count; i++) {
		size_t size = sizeof(value) - 1;

		if (sysctlbyname(word[i], value, &size, NULL, 0) != 0) {
			snprintf(line, sizeof(line), "%s: %s\n", word[i], strerror(errno));
		} else if (size == 4) {
			snprintf(line, sizeof(line), "%s: %u\n", word[i], *(uint32_t *)value);
		} else if (size == 8) {
			snprintf(line, sizeof(line), "%s: %llu\n", word[i], (unsigned long long)*(uint64_t *)value);
		} else {
			value[size] = 0;
			snprintf(line, sizeof(line), "%s: %s\n", word[i], value);
		}
		says(fd, line);
	}
}

/* "mem": the kernel's memory by tag (mach_memory_info, as zprint has it), the 25 biggest */
static int
by_size(const void *a, const void *b)
{
	uint64_t x = ((const mach_memory_info_t *)a)->size, y = ((const mach_memory_info_t *)b)->size;

	return x < y ? 1 : x > y ? -1 : 0;
}

static void
do_mem(int fd)
{
	mach_zone_name_array_t names = NULL;
	mach_zone_info_array_t zones = NULL;
	mach_memory_info_array_t info = NULL;
	mach_msg_type_number_t name_count = 0, zone_count = 0, info_count = 0;
	host_priv_t priv = MACH_PORT_NULL;
	char line[256];
	kern_return_t kr;

	host_get_host_priv_port(mach_host_self(), &priv);
	kr = mach_memory_info(priv != MACH_PORT_NULL ? priv : mach_host_self(), &names, &name_count, &zones, &zone_count,
	    &info, &info_count);
	if (kr != KERN_SUCCESS) {
		snprintf(line, sizeof(line), "mem: mach_memory_info: %s\n", mach_error_string(kr));
		says(fd, line);
		return;
	}
	uint64_t zone_total = 0;
	for (mach_msg_type_number_t i = 0; i < zone_count; i++) {
		zone_total += zones[i].mzi_cur_size;
	}
	snprintf(line, sizeof(line), "zones: %u, %llu MB in all\n", zone_count, (unsigned long long)(zone_total >> 20));
	says(fd, line);
	qsort(info, info_count, sizeof(info[0]), by_size);
	for (mach_msg_type_number_t i = 0; i < info_count && i < 25; i++) {
		snprintf(line, sizeof(line), "%8llu KB  flags %04llx tag %3llu  site %016llx  %.80s\n",
		    (unsigned long long)(info[i].size >> 10), (unsigned long long)info[i].flags,
		    (unsigned long long)info[i].tag, (unsigned long long)info[i].site, info[i].name);
		says(fd, line);
	}
	/* (the biggest zones too) */
	for (int pass = 0; pass < 10; pass++) {
		mach_msg_type_number_t best = zone_count;

		for (mach_msg_type_number_t i = 0; i < zone_count; i++) {
			if (zones[i].mzi_cur_size != 0 && (best == zone_count || zones[i].mzi_cur_size > zones[best].mzi_cur_size)) {
				best = i;
			}
		}
		if (best == zone_count) {
			break;
		}
		snprintf(line, sizeof(line), "zone %-40.40s %8llu KB\n", names[best].mzn_name,
		    (unsigned long long)(zones[best].mzi_cur_size >> 10));
		says(fd, line);
		zones[best].mzi_cur_size = 0;
	}
}

/*
 * "dt": the firmware memory map the loader left in the device tree (/chosen hakios-efi-memory-map,
 * { start, size, type } words), with each free block (type 7) marked.
 */
static void
do_dt(int fd)
{
	io_registry_entry_t chosen = IORegistryEntryFromPath(kIOMainPortDefault, "IODeviceTree:/chosen");
	CFTypeRef value;
	char line[200];

	if (chosen == MACH_PORT_NULL) {
		says(fd, "dt: no /chosen\n");
		return;
	}
	value = IORegistryEntryCreateCFProperty(chosen, CFSTR("hakios-efi-memory-map"), kCFAllocatorDefault, 0);
	IOObjectRelease(chosen);
	if (value == NULL || CFGetTypeID(value) != CFDataGetTypeID()) {
		says(fd, "dt: no hakios-efi-memory-map (an older loader)\n");
		if (value != NULL) {
			CFRelease(value);
		}
		return;
	}
	const uint64_t *word = (const uint64_t *)CFDataGetBytePtr(value);
	CFIndex count = CFDataGetLength(value) / (3 * (CFIndex)sizeof(uint64_t));
	uint64_t free_total = 0;

	for (CFIndex i = 0; i < count; i++, word += 3) {
		snprintf(line, sizeof(line), "%010llx - %010llx  type %2llu  %6llu MB%s\n", (unsigned long long)word[0],
		    (unsigned long long)(word[0] + word[1]), (unsigned long long)word[2], (unsigned long long)(word[1] >> 20),
		    word[2] == 7 ? "  free" : "");
		says(fd, line);
		if (word[2] == 7) {
			free_total += word[1];
		}
	}
	snprintf(line, sizeof(line), "%ld ranges, %llu MB free\n", (long)count, (unsigned long long)(free_total >> 20));
	says(fd, line);
	CFRelease(value);
}

static void
do_run(int fd, char **argv)
{
	posix_spawn_file_actions_t actions;
	int out[2], status = 0, error;
	pid_t pid;
	char buffer[4096];
	time_t began = time(NULL);
	bool killed = false;

	if (pipe(out) != 0) {
		says(fd, "rshell: no pipe\n");
		return;
	}
	posix_spawn_file_actions_init(&actions);
	posix_spawn_file_actions_addopen(&actions, 0, "/dev/null", O_RDONLY, 0);
	posix_spawn_file_actions_adddup2(&actions, out[1], 1);
	posix_spawn_file_actions_adddup2(&actions, out[1], 2);
	posix_spawn_file_actions_addclose(&actions, out[0]);
	error = posix_spawn(&pid, argv[0], &actions, NULL, argv, environ);
	posix_spawn_file_actions_destroy(&actions);
	close(out[1]);
	if (error != 0) {
		snprintf(buffer, sizeof(buffer), "rshell: %s: %s\n", argv[0], strerror(error));
		says(fd, buffer);
		close(out[0]);
		return;
	}
	for (;;) {
		struct pollfd p = { .fd = out[0], .events = POLLIN };
		int ready = poll(&p, 1, 1000);

		if (ready > 0) {
			ssize_t n = read(out[0], buffer, sizeof(buffer));

			if (n <= 0) {
				break;
			}
			say(fd, buffer, (size_t)n);
		} else if (!killed && time(NULL) - began > RUN_SECONDS) {
			kill(pid, SIGKILL);
			killed = true;
			says(fd, "\n[killed after 60 s]\n");
		}
	}
	close(out[0]);
	waitpid(pid, &status, 0);
	if (WIFEXITED(status)) {
		snprintf(buffer, sizeof(buffer), "[exit %d]\n", WEXITSTATUS(status));
	} else {
		snprintf(buffer, sizeof(buffer), "[signal %d]\n", WIFSIGNALED(status) ? WTERMSIG(status) : 0);
	}
	says(fd, buffer);
}

static void
serve(int fd)
{
	char line[LINE_MAX_], *word[WORDS_MAX];
	size_t have = 0;

	says(fd, "rshell on HakiOS: ls DIR, cat FILE, put PATH SIZE, dmesg, sysctl NAME..., mem, dt, reboot, exit, or a program (full path)\n"
	    "rshell$ ");
	for (;;) {
		ssize_t n = read(fd, line + have, sizeof(line) - 1 - have);
		char *end;

		if (n <= 0) {
			return;
		}
		have += (size_t)n;
		line[have] = 0;
		while ((end = memchr(line, '\n', have)) != NULL) {
			size_t used = (size_t)(end - line) + 1;
			int count;

			*end = 0;
			if (end > line && end[-1] == '\r') {
				end[-1] = 0;
			}
			count = words(line, word);
			if (count > 0) {
				if (strcmp(word[0], "exit") == 0) {
					return;
				} else if (strcmp(word[0], "ls") == 0) {
					do_ls(fd, count > 1 ? word[1] : "/");
				} else if (strcmp(word[0], "cat") == 0 && count > 1) {
					do_cat(fd, word[1]);
				} else if (strcmp(word[0], "dmesg") == 0) {
					do_dmesg(fd);
				} else if (strcmp(word[0], "sysctl") == 0) {
					do_sysctl(fd, count, word);
				} else if (strcmp(word[0], "mem") == 0) {
					do_mem(fd);
				} else if (strcmp(word[0], "dt") == 0) {
					do_dt(fd);
				} else if (strcmp(word[0], "put") == 0 && count > 2) {
					size_t taken = do_put(fd, word[1], word[2], line + used, have - used);

					used += taken;
				} else if (strcmp(word[0], "reboot") == 0) {
					/* the phone restarts; a fastboot boot is not kept, so it comes up in its own system */
					says(fd, "rebooting\n");
					sync();
					reboot(0);
					says(fd, "reboot: refused\n");
				} else {
					do_run(fd, word);
				}
			}
			says(fd, "rshell$ ");
			memmove(line, line + used, have - used);
			have -= used;
		}
		if (have == sizeof(line) - 1) {
			have = 0;               /* (a line too long: dropped) */
		}
	}
}

/*
 * "put PATH SIZE": the next SIZE bytes on the connection are the file PATH (made, with the directories
 * above it; replaced if it was there). `pending' holds what was read past the command line already;
 * the number of its bytes the file took is returned. For firmware too large for the boot image, put into
 * the memory filesystem (/private/var) for a test (scratch/rsh-put.py on the computer).
 */
static size_t
do_put(int fd, const char *path, const char *size_text, const char *pending, size_t pending_size)
{
	char dir[1024], buffer[65536];
	long long size = atoll(size_text), left;
	size_t used = 0;
	int out;

	if (size < 0 || strlen(path) >= sizeof(dir)) {
		says(fd, "put: bad arguments\n");
		return 0;
	}
	strlcpy(dir, path, sizeof(dir));
	for (char *slash = strchr(dir + 1, '/'); slash != NULL; slash = strchr(slash + 1, '/')) {
		*slash = 0;
		(void)mkdir(dir, 0755);
		*slash = '/';
	}
	out = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	left = size;
	if (pending_size > 0 && left > 0) {
		used = pending_size < (size_t)left ? pending_size : (size_t)left;
		if (out >= 0 && write(out, pending, used) != (ssize_t)used) {
			close(out);
			out = -1;
		}
		left -= (long long)used;
	}
	while (left > 0) {
		ssize_t n = read(fd, buffer, left < (long long)sizeof(buffer) ? (size_t)left : sizeof(buffer));

		if (n <= 0) {
			break;
		}
		if (out >= 0 && write(out, buffer, (size_t)n) != n) {
			close(out);
			out = -1;
		}
		left -= n;
	}
	if (out >= 0) {
		close(out);
	}
	if (out < 0 || left != 0) {
		says(fd, "put: FAILED\n");
	} else {
		char done[64];

		snprintf(done, sizeof(done), "put: %lld bytes\n", size);
		says(fd, done);
	}
	return used;
}

/* the kernel's user space watchdog (boot-arg uwdt=SECONDS): "still here", every 10 s */
static void *
pet_thread(void *arg)
{
	(void)arg;
	for (;;) {
		int one = 1;

		sysctlbyname("kern.hakios.uwdt_pet", NULL, NULL, &one, sizeof(one));
		sleep(10);
	}
	return NULL;
}

/* one thread per connection: a client that never goes away no longer locks everybody else out */
static void *
connection_thread(void *arg)
{
	int fd = (int)(intptr_t)arg;

	serve(fd);
	close(fd);
	return NULL;
}

int
main(void)
{
	char arguments[1024] = "";
	size_t size = sizeof(arguments) - 1;
	struct sockaddr_in address = { .sin_len = sizeof(address), .sin_family = AF_INET, .sin_port = htons(PORT) };
	int listener, one = 1;

	if (sysctlbyname("kern.bootargs", arguments, &size, NULL, 0) != 0 || strstr(arguments, "rshell=1") == NULL) {
		return 0;                       /* not asked for */
	}
	signal(SIGPIPE, SIG_IGN);
	listener = socket(AF_INET, SOCK_STREAM, 0);
	if (listener < 0) {
		perror("rshell: socket");
		return 1;
	}
	setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
	if (bind(listener, (struct sockaddr *)&address, sizeof(address)) != 0 || listen(listener, 2) != 0) {
		perror("rshell: bind/listen");
		return 1;
	}
	printf("rshell: listening on TCP port %d\n", PORT);
	fflush(stdout);
	pthread_t pet;
	if (pthread_create(&pet, NULL, pet_thread, NULL) == 0) {
		pthread_detach(pet);
	}
	for (;;) {
		int fd = accept(listener, NULL, NULL);
		pthread_t thread;

		if (fd < 0) {
			continue;
		}
		if (pthread_create(&thread, NULL, connection_thread, (void *)(intptr_t)fd) == 0) {
			pthread_detach(thread);
		} else {
			serve(fd);              /* (no thread to be had: as before) */
			close(fd);
		}
	}
}
