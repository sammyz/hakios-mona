/*
 * libhakios.bt.dylib: DYLD_INSERT_LIBRARIES tracer (modeled on inject_fairplay.c) for
 * iOS's Bluetooth daemons (BlueTool, BTServer, bluetoothd, WirelessRadioManagerd).
 *
 * Logs every transport probe (IOServiceMatching, IOServiceOpen, IOConnectCallMethod,
 * open/access/stat, tcgetattr/tcsetattr/ioctl), XPC service lookup, MobileGestalt key,
 * entitlement check, and exit/abort path to stderr (/dev/console).
 */

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <mach/mach.h>
#include <mach-o/dyld.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/ucontext.h>
#include <termios.h>
#include <unistd.h>

typedef void *xpc_connection_t;
extern xpc_connection_t xpc_connection_create_mach_service(const char *name, void *queue, uint64_t flags);
extern CFTypeRef MGCopyAnswer(CFStringRef key);
extern CFTypeRef SecTaskCopyValueForEntitlement(void *task, CFStringRef entitlement, CFErrorRef *error);
extern kern_return_t bootstrap_look_up(mach_port_t bootstrap, const char *name, mach_port_t *service);
extern const void *_dyld_get_shared_cache_range(size_t *length);

#define CACHE_BASE 0x180000000UL

static uintptr_t slide;
static uintptr_t own_slide;
static char proc_tag[32];
static bool ours;

static void
say(const char *format, ...)
{
	char line[512];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 1) {
		n = sizeof(line) - 1;
	}
	write(2, line, (size_t)n);
}

static void
frames_from(uintptr_t fp, char *text, size_t size)
{
	size_t used = 0;

	text[0] = 0;
	for (unsigned i = 0; i < 8 && fp != 0 && (fp & 7) == 0 && used + 22 < size; i++) {
		uintptr_t next = ((uintptr_t *)fp)[0], ret = ((uintptr_t *)fp)[1];

		if (ret == 0) {
			break;
		}
		used += (size_t)snprintf(text + used, size - used, " %#lx", ret - slide);
		fp = next > fp ? next : 0;
	}
}

static void
say_the_fault(int sig, siginfo_t *info, void *context_in)
{
	ucontext_t *context = context_in;
	uintptr_t pc = 0, fp = 0;
	char frames[200] = "";

	if (context != NULL && context->uc_mcontext != NULL) {
		pc = (uintptr_t)context->uc_mcontext->__ss.__pc;
		fp = (uintptr_t)context->uc_mcontext->__ss.__fp;
	}
	frames_from(fp, frames, sizeof(frames));
	say("hakios: %s: signal %d addr %p pc %#lx (cache %#lx, own %#lx) from%s\n",
	    proc_tag, sig, info != NULL ? info->si_addr : NULL, pc, pc - slide, pc - own_slide, frames);
	signal(sig, SIG_DFL);
	raise(sig);
}

static bool
interesting_path(const char *path)
{
	if (path == NULL) {
		return false;
	}
	return strstr(path, "/dev/") != NULL || strstr(path, "uart") != NULL ||
	       strstr(path, "Blue") != NULL || strstr(path, "blue") != NULL ||
	       strstr(path, "BT") != NULL || strstr(path, "bt") != NULL ||
	       strstr(path, "Wireless") != NULL || strstr(path, "firmware") != NULL;
}

static CFMutableDictionaryRef
watched_IOServiceMatching(const char *name)
{
	CFMutableDictionaryRef m = IOServiceMatching(name);

	if (ours) {
		say("hakios: %s: IOServiceMatching(\"%s\") -> %s\n",
		    proc_tag, name ? name : "(null)", m ? "dict" : "NULL");
	}
	return m;
}

static kern_return_t
watched_IOServiceGetMatchingServices(mach_port_t port, CFDictionaryRef matching, io_iterator_t *existing)
{
	kern_return_t kr = IOServiceGetMatchingServices(port, matching, existing);

	if (ours) {
		io_object_t first = existing ? IOIteratorNext(*existing) : 0;

		say("hakios: %s: IOServiceGetMatchingServices -> %#x (%s)\n",
		    proc_tag, kr, first ? "MATCHED" : "empty");
		if (first) {
			IOObjectRelease(first);
			IOIteratorReset(*existing);
		}
	}
	return kr;
}

static io_service_t
watched_IOServiceGetMatchingService(mach_port_t port, CFDictionaryRef matching)
{
	io_service_t svc = IOServiceGetMatchingService(port, matching);

	if (ours) {
		say("hakios: %s: IOServiceGetMatchingService -> %s\n",
		    proc_tag, svc ? "MATCHED" : "NONE");
	}
	return svc;
}

static kern_return_t
watched_IOServiceOpen(io_service_t service, task_port_t task, uint32_t type, io_connect_t *connect)
{
	kern_return_t kr = IOServiceOpen(service, task, type, connect);

	if (ours) {
		say("hakios: %s: IOServiceOpen(type %u) -> %#x\n", proc_tag, type, kr);
	}
	return kr;
}

static kern_return_t
watched_IOConnectCallMethod(mach_port_t conn, uint32_t sel, const uint64_t *in, uint32_t in_cnt,
    const void *in_str, size_t in_str_cnt, uint64_t *out, uint32_t *out_cnt,
    void *out_str, size_t *out_str_cnt)
{
	kern_return_t kr = IOConnectCallMethod(conn, sel, in, in_cnt, in_str, in_str_cnt,
	    out, out_cnt, out_str, out_str_cnt);

	if (ours) {
		say("hakios: %s: IOConnectCallMethod(sel %u, in=%u, instr=%zu) -> %#x\n",
		    proc_tag, sel, in_cnt, in_str_cnt, kr);
	}
	return kr;
}


/*
 * BlueTool's scripts: it looks for /etc/bluetool/<model or platform>.<boot|init|deepsleep>.script (and in
 * /usr/share/firmware/bluetooth/), on the read-only system volume; with none it waits for a Wi-Fi vendor and
 * a Broadcom firmware that are not there and times out ("BlueTool timed out running boot script!"). Ours are
 * in our own image: /redwood/etc/bluetool/<boot|init|deepsleep>.script (userland/etc/bluetool).
 */
static const char *
remap_path(const char *path, char *buffer, size_t size)
{
	static const char *const prefixes[] = { "/etc/bluetool/", "/private/etc/bluetool/", "/usr/share/firmware/bluetooth/" };
	static const char *const kinds[] = { "boot", "init", "deepsleep" };

	if (path == NULL) {
		return path;
	}
	for (unsigned i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); i++) {
		size_t length = strlen(prefixes[i]);
		const char *rest = path + length, *name = rest;
		char kind[32];

		if (strncmp(path, prefixes[i], length) != 0 || *rest == 0) {
			continue;
		}
		for (unsigned k = 0; k < sizeof(kinds) / sizeof(kinds[0]); k++) {
			snprintf(kind, sizeof(kind), ".%s.script", kinds[k]);
			size_t rl = strlen(rest), kl = strlen(kind);
			if (rl > kl && strcmp(rest + rl - kl, kind) == 0) {
				snprintf(kind, sizeof(kind), "%s.script", kinds[k]);
				name = kind;
				break;
			}
		}
		snprintf(buffer, size, "/redwood/etc/bluetool/%s", name);
		if (access(buffer, F_OK) == 0) {
			say("hakios: %s: %s -> %s\n", proc_tag, path, buffer);
			return buffer;
		}
		return path;
	}
	return path;
}

/*
 * The paired devices kept between boots. /private/var starts empty at every boot, and bluetoothd keeps
 * what it knows of a paired device (name, services, AACP state) in its system group container -- whose
 * name containermanagerd makes up anew each boot -- and the link key in the keychain (init puts the
 * keychain back, from userland/build.sh's bt-pairing). So the first time bluetoothd opens its devices
 * file and finds it missing or empty, the copy in the image is put there first: the AirPods are paired.
 */
#define DEVICES_FILE    "/Library/Preferences/com.apple.MobileBluetooth.devices.plist"
#define DEVICES_SEED    "/redwood/etc/bt/devices.plist"

static void
seed_devices(const char *path)
{
	static bool done;
	size_t pl, dl = strlen(DEVICES_FILE);
	struct stat st;
	char buffer[65536];
	int in, out;
	ssize_t n;

	if (done || path == NULL || (pl = strlen(path)) <= dl || strcmp(path + pl - dl, DEVICES_FILE) != 0) {
		return;
	}
	done = true;
	if (stat(path, &st) == 0 && st.st_size > 0) {
		return;                 /* (it has one already: this boot's) */
	}
	if ((in = open(DEVICES_SEED, O_RDONLY)) < 0) {
		return;
	}
	n = read(in, buffer, sizeof(buffer));
	close(in);
	if (n <= 0 || (out = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0600)) < 0) {
		say("hakios: %s: the paired devices could not be put back at %s\n", proc_tag, path);
		return;
	}
	if (write(out, buffer, (size_t)n) == n) {
		say("hakios: %s: the paired devices put back (%zd bytes) at %s\n", proc_tag, n, path);
	}
	close(out);
}

static int
watched_open(const char *path, int flags, ...)
{
	mode_t mode = 0;
	int fd;

	if ((flags & O_CREAT) != 0) {
		va_list ap;
		va_start(ap, flags);
		mode = (mode_t)va_arg(ap, int);
		va_end(ap);
	}
	char mapped[512];

	path = remap_path(path, mapped, sizeof(mapped));
	seed_devices(path);
	fd = open(path, flags, mode);
	if (ours && (interesting_path(path) || fd < 0)) {
		say("hakios: %s: open(\"%s\", %#x) -> %d (%s)\n",
		    proc_tag, path ? path : "(null)", flags, fd, fd < 0 ? strerror(errno) : "ok");
	}
	return fd;
}

static int
watched_stat(const char *path, struct stat *out)
{
	char mapped[512];
	int rc;

	path = remap_path(path, mapped, sizeof(mapped));
	rc = stat(path, out);

	if (ours && interesting_path(path)) {
		say("hakios: %s: stat(\"%s\") -> %d\n", proc_tag, path ? path : "(null)", rc);
	}
	return rc;
}

static int
watched_access(const char *path, int mode)
{
	char mapped[512];
	int rc;

	path = remap_path(path, mapped, sizeof(mapped));
	rc = access(path, mode);

	if (ours && interesting_path(path)) {
		say("hakios: %s: access(\"%s\") -> %d\n", proc_tag, path ? path : "(null)", rc);
	}
	return rc;
}

static int
watched_tcgetattr(int fd, struct termios *t)
{
	int rc = tcgetattr(fd, t);

	if (ours) {
		say("hakios: %s: tcgetattr(fd %d) -> %d\n", proc_tag, fd, rc);
	}
	return rc;
}

static int
watched_tcsetattr(int fd, int opt, const struct termios *t)
{
	int rc = tcsetattr(fd, opt, t);

	if (ours) {
		say("hakios: %s: tcsetattr(fd %d, speed %lu) -> %d\n",
		    proc_tag, fd, t ? (unsigned long)cfgetospeed(t) : 0UL, rc);
	}
	return rc;
}

static xpc_connection_t
watched_xpc_connection_create_mach_service(const char *name, void *queue, uint64_t flags)
{
	xpc_connection_t c = xpc_connection_create_mach_service(name, queue, flags);

	if (ours) {
		say("hakios: %s: xpc_mach_service(\"%s\", flags %#llx) -> %s\n",
		    proc_tag, name ? name : "(null)", (unsigned long long)flags, c ? "conn" : "NULL");
	}
	return c;
}

static kern_return_t
watched_bootstrap_look_up(mach_port_t bp, const char *name, mach_port_t *svc)
{
	kern_return_t kr = bootstrap_look_up(bp, name, svc);

	if (ours) {
		say("hakios: %s: bootstrap_look_up(\"%s\") -> %#x\n", proc_tag, name ? name : "(null)", kr);
	}
	return kr;
}

static CFTypeRef
watched_MGCopyAnswer(CFStringRef key)
{
	CFTypeRef ans = MGCopyAnswer(key);

	/*
	 * BlueTool only looks for override scripts (/etc/bluetool/<model>.<kind>.script, see remap_path) on a
	 * "Vendor" or "Internal" install, which it tells from ReleaseType; there is none here, so it says Vendor
	 */
	if (ans == NULL && key != NULL && strcmp(proc_tag, "BlueTool") == 0 &&
	    CFStringCompare(key, CFSTR("ReleaseType"), 0) == kCFCompareEqualTo) {
		ans = CFRetain(CFSTR("Vendor"));
		say("hakios: %s: MGCopyAnswer(\"ReleaseType\") -> \"Vendor\" (ours)\n", proc_tag);
		return ans;
	}
	if (ours) {
		char buf[96] = "(?)";
		if (key != NULL) {
			CFStringGetCString(key, buf, sizeof(buf), kCFStringEncodingUTF8);
		}
		say("hakios: %s: MGCopyAnswer(\"%s\") -> %s\n", proc_tag, buf, ans ? "set" : "NULL");
	}
	return ans;
}

static CFTypeRef
watched_SecTaskCopyValueForEntitlement(void *task, CFStringRef ent, CFErrorRef *err)
{
	CFTypeRef val = SecTaskCopyValueForEntitlement(task, ent, err);

	if (ours) {
		char buf[96] = "(?)";
		if (ent != NULL) {
			CFStringGetCString(ent, buf, sizeof(buf), kCFStringEncodingUTF8);
		}
		say("hakios: %s: entitlement(\"%s\") -> %s\n", proc_tag, buf, val ? "held" : "NONE");
	}
	return val;
}

static void
watched_exit(int status)
{
	char frames[200] = "";

	if (ours) {
		frames_from((uintptr_t)__builtin_frame_address(0), frames, sizeof(frames));
		say("hakios: %s: exit(%d) from%s\n", proc_tag, status, frames);
	}
	exit(status);
}

static void
watched__exit(int status)
{
	char frames[200] = "";

	if (ours) {
		frames_from((uintptr_t)__builtin_frame_address(0), frames, sizeof(frames));
		say("hakios: %s: _exit(%d) from%s\n", proc_tag, status, frames);
	}
	_exit(status);
}

static void
watched_abort(void)
{
	char frames[200] = "";

	if (ours) {
		frames_from((uintptr_t)__builtin_frame_address(0), frames, sizeof(frames));
		say("hakios: %s: abort() from%s\n", proc_tag, frames);
	}
	abort();
}


static FILE *
watched_fopen(const char *path, const char *mode)
{
	char mapped[512];

	return fopen(remap_path(path, mapped, sizeof(mapped)), mode);
}

__attribute__((used)) static struct {
	const void *ours, *theirs;
} interposed[] __attribute__((section("__DATA,__interpose"))) = {
	{ (const void *)watched_IOServiceMatching, (const void *)IOServiceMatching },
	{ (const void *)watched_IOServiceGetMatchingServices, (const void *)IOServiceGetMatchingServices },
	{ (const void *)watched_IOServiceGetMatchingService, (const void *)IOServiceGetMatchingService },
	{ (const void *)watched_IOServiceOpen, (const void *)IOServiceOpen },
	{ (const void *)watched_IOConnectCallMethod, (const void *)IOConnectCallMethod },
	{ (const void *)watched_open, (const void *)open },
	{ (const void *)watched_stat, (const void *)stat },
	{ (const void *)watched_access, (const void *)access },
	{ (const void *)watched_fopen, (const void *)fopen },
	{ (const void *)watched_tcgetattr, (const void *)tcgetattr },
	{ (const void *)watched_tcsetattr, (const void *)tcsetattr },
	{ (const void *)watched_xpc_connection_create_mach_service, (const void *)xpc_connection_create_mach_service },
	{ (const void *)watched_bootstrap_look_up, (const void *)bootstrap_look_up },
	{ (const void *)watched_MGCopyAnswer, (const void *)MGCopyAnswer },
	{ (const void *)watched_SecTaskCopyValueForEntitlement, (const void *)SecTaskCopyValueForEntitlement },
	{ (const void *)watched_exit, (const void *)exit },
	{ (const void *)watched__exit, (const void *)_exit },
	{ (const void *)watched_abort, (const void *)abort },
};

__attribute__((constructor))
static void
hakios_bt_inject_init(void)
{
	const char *name = getprogname();
	size_t len = 0;
	struct sigaction sa;

	if (name == NULL) {
		return;
	}
	ours = strcmp(name, "BlueTool") == 0 || strcmp(name, "BTServer") == 0 ||
	       strcmp(name, "bluetoothd") == 0 || strcmp(name, "WirelessRadioManagerd") == 0;
	if (!ours) {
		return;
	}
	strlcpy(proc_tag, name, sizeof(proc_tag));
	slide = (uintptr_t)_dyld_get_shared_cache_range(&len) - CACHE_BASE;
	own_slide = (uintptr_t)_dyld_get_image_vmaddr_slide(0);
	memset(&sa, 0, sizeof(sa));
	sa.sa_sigaction = say_the_fault;
	sa.sa_flags = SA_SIGINFO | SA_RESETHAND;
	sigaction(SIGSEGV, &sa, NULL);
	sigaction(SIGBUS, &sa, NULL);
	sigaction(SIGABRT, &sa, NULL);
	sigaction(SIGILL, &sa, NULL);
	say("hakios: %s: libhakios.bt.dylib active (pid %d, uid %u)\n", proc_tag, getpid(), getuid());
}
