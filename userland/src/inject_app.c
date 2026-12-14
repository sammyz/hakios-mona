/*
 * libhakios.app.dylib: code of ours inside an application, to find out why it dies (see inject.c
 * for how it gets there; build.sh's INJECT names the programs).
 *
 * An application that is launched and gone again in a third of a second leaves nothing behind here:
 * there is no crash reporter in this system, and what it writes on its standard error goes nowhere.
 * This gives it a standard error -- the console -- so that the Swift runtime's last words are read,
 * and says the frames of the stack when a signal kills it, under the dyld shared cache's slide,
 * which `ipsw dyld a2s <cache> <address>` turns back into names.
 */
#include <dispatch/dispatch.h>
#include <spawn.h>
#include <sys/stat.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <execinfo.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <mach-o/dyld.h>
#include <signal.h>
#include <stdarg.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

extern const void *_dyld_get_shared_cache_range(size_t *length);

#define CACHE_BASE 0x180000000UL

static uintptr_t slide;
static char crash_text[4096];           /* what crash_note() kept (below) */
static void crash_note(const char *text);
extern int hakios_cxx_exception(char *buffer, size_t size);   /* src/inject_cxx.cpp */
extern void *hakios_cxx_object(void);
static void ns_exception_note(id exception);
/* sys/reason.h: the exit reason the kernel keeps and the crash report shows ("termination") */
extern void abort_with_reason(uint32_t reason_namespace, uint64_t reason_code, const char *reason_string,
    uint64_t reason_flags) __attribute__((noreturn));
#define OS_REASON_OBJC_NS       14
static int console = -1;
static const char *who = "?";

static void
say(const char *text, size_t length)
{
	static int file = -2;

	if (console < 0) {
		console = open("/dev/console", O_WRONLY);
	}
	(void)write(console >= 0 ? console : 2, text, length);
	/*
	 * A sandboxed application may not open the console at all: the same lines go into
	 * hakios.log in its own temporary directory as well ($TMPDIR, inside its data container).
	 */
	if (file == -2) {
		char path[1024];
		size_t got = confstr(_CS_DARWIN_USER_TEMP_DIR, path, sizeof(path) - 16);

		file = -1;
		if (got > 0 && got < sizeof(path) - 16) {
			strlcat(path, "/hakios.log", sizeof(path));
			file = open(path, O_WRONLY | O_CREAT | O_APPEND, 0644);
		}
	}
	if (file >= 0) {
		(void)write(file, text, length);
	}
}

static void
killed(int number, siginfo_t *info, void *context)
{
	void *frames[32];
	char line[900];
	int n = backtrace(frames, 32), k;

	(void)context;
	k = snprintf(line, sizeof(line), "hakios: %s: SIGNAL %d at %p (the cache's slide %#lx), the stack:", who, number,
	    info != NULL ? info->si_addr : NULL, (unsigned long)slide);
	for (int i = 0; i < n && k < (int)sizeof(line) - 24; i++) {
		k += snprintf(line + k, sizeof(line) - (size_t)k, " %#lx", (unsigned long)((uintptr_t)frames[i] - slide));
	}
	line[k++] = '\n';
	say(line, (size_t)k);
	signal(number, SIG_DFL);
	if (number == SIGABRT) {
		/* an uncaught C++ exception (libc++abi's terminate handler aborts with it still current) */
		char cxx[1024];
		int c = hakios_cxx_exception(cxx, sizeof(cxx) - 1);
		if (c > 0) {
			c = c < (int)sizeof(cxx) - 1 ? c : (int)sizeof(cxx) - 2;
			cxx[c] = '\n';
			say(cxx, (size_t)c + 1);
			cxx[c] = 0;
			crash_note(" | ");
			crash_note(cxx);
			void *object = strstr(cxx, "NSException") != NULL ? hakios_cxx_object() : NULL;
			if (object != NULL && *(id *)object != NULL) {
				ns_exception_note(*(id *)object);
			}
		}
	}
	if (number == SIGABRT && crash_text[0] != 0) {
		/* what was noted (exceptions, the library's own start) as the exit reason: the report's "termination" */
		abort_with_reason(OS_REASON_OBJC_NS, 1, crash_text, 0);
	}
	raise(number);
}

/*
 * Two things an application does on its way to a download, said out loud. Sileo queues a package and
 * nothing happens: no connection is made and no error is shown, so the question is how far it gets --
 * does it ask UIKit for a background task (a round trip to another daemon, which can wait for ever if
 * that daemon does not answer), and does it ever start a URL session task, for what address.
 */
static unsigned long (*begin_task)(id, SEL, id);
static void (*resume_task)(id, SEL);

static unsigned long
watched_begin_task(id self, SEL cmd, id handler)
{
	unsigned long task;
	char line[160];
	int n;

	n = snprintf(line, sizeof(line), "hakios: %s: asking UIKit for a background task\n", who);
	say(line, (size_t)(n > 0 ? n : 0));
	task = begin_task(self, cmd, handler);
	n = snprintf(line, sizeof(line), "hakios: %s: the background task is %lu\n", who, task);
	say(line, (size_t)(n > 0 ? n : 0));
	return task;
}

static void
watched_resume_task(id self, SEL cmd)
{
	const char *(*string)(id, SEL) = (const char *(*)(id, SEL))objc_msgSend;
	id (*get)(id, SEL) = (id (*)(id, SEL))objc_msgSend;
	const char *url = "?";
	char line[700];
	id request, address, text;
	int n;

	request = get(self, sel_registerName("originalRequest"));
	address = request != NULL ? get(request, sel_registerName("URL")) : NULL;
	text = address != NULL ? get(address, sel_registerName("absoluteString")) : NULL;
	if (text != NULL) {
		url = string(text, sel_registerName("UTF8String"));
	}
	n = snprintf(line, sizeof(line), "hakios: %s: starting a session task for %s\n", who,
	    url != NULL ? url : "?");
	say(line, (size_t)(n > 0 ? n : 0));
	resume_task(self, cmd);
}

/*
 * One setting of Sileo's, set for it at every start: "Show Packages From Canister" (ShowProvisional,
 * on by default). Canister is the search service Sileo asks about packages, and where its servers
 * cannot be reached the asking never stops -- 3810 session tasks in two minutes in one run here,
 * and the download of a package never gets its turn among them. With the setting off Sileo keeps to
 * the repositories themselves, which work. The prefix lives in memory and is new at every boot, so
 * there is nowhere to keep this but here. It is done on the main queue, not here in the library's
 * own initializer: at that point Foundation is loaded but has not run its own initializers yet, and
 * asking it for the defaults then kills the application before it says a word.
 */
static void
keep_to_the_repositories(void)
{
	id (*get)(id, SEL) = (id (*)(id, SEL))objc_msgSend;
	id (*from_text)(id, SEL, const char *) = (id (*)(id, SEL, const char *))objc_msgSend;
	void (*set_bool)(id, SEL, signed char, id) = (void (*)(id, SEL, signed char, id))objc_msgSend;
	id defaults = (id)objc_getClass("NSUserDefaults");
	id key = from_text((id)objc_getClass("NSString"), sel_registerName("stringWithUTF8String:"), "ShowProvisional");

	if (defaults == NULL || key == NULL) {
		return;
	}
	defaults = get(defaults, sel_registerName("standardUserDefaults"));
	if (defaults != NULL) {
		set_bool(defaults, sel_registerName("setBool:forKey:"), 0, key);
		say("hakios: Sileo: its Canister search is turned off (it is not reachable here)\n", 73);
	}
}

/*
 * apt-get install, not its simulation (-s...): the one that ends in "Unable to fetch some archives"
 * when Sileo runs it and installs the package when a terminal runs the same command.
 */
static int
apt_install(char *const argv[])
{
	int install = 0;

	if (argv == NULL || argv[0] == NULL || strcmp(argv[0], "apt-get") != 0) {
		return 0;
	}
	for (int i = 1; argv[i] != NULL; i++) {
		if (argv[i][0] == '-' && argv[i][1] == 's') {
			return 0;
		}
		install |= strcmp(argv[i], "install") == 0;
	}
	return install;
}

/*
 * What apt says goes to Sileo, which shows a line of it at most. Run the same apt-get, with the same
 * descriptors, credential and environment, under a shell that first says on the console who it runs
 * as, what lies in apt's archives and what Sileo's index says of the package, and afterwards how apt
 * ended and what the archives hold then. This is how "Unable to fetch some archives" was found: the
 * archives were empty, Sileo's /bin/mv having never run.
 */
static int
spawn_apt_said(pid_t *pid, const posix_spawn_file_actions_t *actions, const posix_spawnattr_t *attr,
    char *const argv[], char *const envp[])
{
	static char script[] =
	    "exec 7>/dev/console; J=/var/jb\n"
	    "echo \"hakios: apt-get runs as $($J/usr/bin/id), in $(pwd)\" >&7\n"
	    "$J/bin/ls -ln $J/var/cache/apt/archives $J/var/lib/apt/sileolists >&7 2>&1\n"
	    "for a in \"$@\"; do case $a in -*|install) ;; *) p=${a%%=*}\n"
	    "  echo \"hakios: $p in sileolists:\" >&7\n"
	    "  $J/usr/bin/grep -h -A30 \"^Package: $p\\$\" $J/var/lib/apt/sileolists/*Packages 2>&1 | $J/usr/bin/head -40 >&7 ;; esac; done\n"
	    "$J/usr/bin/apt-get \"$@\"\n"
	    "s=$?; echo \"hakios: apt-get exits $s; its archives after:\" >&7\n"
	    "$J/bin/ls -ln $J/var/cache/apt/archives >&7 2>&1; exit $s\n";
	char *wrapped[96];
	int k = 0;

	for (int i = 0; envp != NULL && envp[i] != NULL; i++) {
		char line[600];
		int n = snprintf(line, sizeof(line), "hakios: %s: apt-get's environment: %s\n", who, envp[i]);

		say(line, (size_t)(n < (int)sizeof(line) ? n : (int)sizeof(line) - 1));
	}
	wrapped[k++] = "sh";
	wrapped[k++] = "-c";
	wrapped[k++] = script;
	wrapped[k++] = "apt-get";
	for (int i = 1; argv[i] != NULL && k < 95; i++) {
		wrapped[k++] = argv[i];
	}
	wrapped[k] = NULL;
	return posix_spawn(pid, "/var/jb/bin/sh", actions, attr, wrapped, envp);
}

/*
 * Every program the application starts, with its arguments. Sileo does everything to the system by
 * spawning its set-user-ID helper, which execs apt or dpkg; the arguments are the whole question
 * when apt's answer to Sileo differs from apt's answer on the command line.
 */
static int
watched_spawn(pid_t *pid, const char *path, const posix_spawn_file_actions_t *actions,
    const posix_spawnattr_t *attr, char *const argv[], char *const envp[])
{
	char line[1200];
	int n = snprintf(line, sizeof(line), "hakios: %s: (uid %d) spawns %s", who, (int)getuid(),
	    path != NULL ? path : "?");

	for (int i = 0; argv != NULL && argv[i] != NULL && n < (int)sizeof(line) - 40; i++) {
		n += snprintf(line + n, sizeof(line) - (size_t)n, " %s", argv[i]);
	}
	/*
	 * The size of what it is about to move, while the file is still there: apt refuses the
	 * package Sileo puts in its archives ("Unable to fetch some archives") and takes the very
	 * same package when apt itself fetched it, so the first thing to know is whether the file
	 * is whole.
	 */
	if (argv != NULL && argv[0] != NULL && strcmp(argv[0], "mv") == 0 && argv[1] != NULL) {
		struct stat st;

		if (stat(argv[1], &st) == 0) {
			n += snprintf(line + n, sizeof(line) - (size_t)n, " [%lld bytes]", (long long)st.st_size);
		} else {
			n += snprintf(line + n, sizeof(line) - (size_t)n, " [no such file]");
		}
	}
	n += snprintf(line + n, sizeof(line) - (size_t)n, "\n");
	say(line, (size_t)n);
	if (apt_install(argv)) {
		return spawn_apt_said(pid, actions, attr, argv, envp);
	}
	n = posix_spawn(pid, path, actions, attr, argv, envp);
	if (n != 0) {
		char said[300];
		int k = snprintf(said, sizeof(said), "hakios: %s: ... and that spawn failed: %s\n", who, strerror(n));

		say(said, (size_t)(k < (int)sizeof(said) ? k : (int)sizeof(said) - 1));
	}
	return n;
}

/*
 * A file the application moves or copies itself (NSFileManager, under Swift's FileManager), when it
 * fails: from where, to where, and what the error says. Sileo moves each download into place this
 * way, and says only "The operation couldn't be completed. No such file or directory".
 */
static const char *
text_of(id object)
{
	id (*get)(id, SEL) = (id (*)(id, SEL))objc_msgSend;
	const char *(*utf8)(id, SEL) = (const char *(*)(id, SEL))objc_msgSend;
	id text;

	if (object == NULL) {
		return "(nil)";
	}
	text = (class_respondsToSelector(object_getClass(object), sel_registerName("path")) ?
	    get(object, sel_registerName("path")) : get(object, sel_registerName("description")));
	return text != NULL ? utf8(text, sel_registerName("UTF8String")) : "?";
}

static signed char (*move_url)(id, SEL, id, id, id *), (*copy_url)(id, SEL, id, id, id *);
static signed char (*move_path)(id, SEL, id, id, id *), (*copy_path)(id, SEL, id, id, id *);

static signed char
file_said(const char *what, signed char ok, id from, id to, id error)
{
	if (!ok) {
		char line[1400];
		int n = snprintf(line, sizeof(line), "hakios: %s: %s %s -> %s failed: %s\n", who, what, text_of(from),
		    text_of(to), error != NULL ? text_of(error) : "(no error given)");

		say(line, (size_t)(n < (int)sizeof(line) ? n : (int)sizeof(line) - 1));
	}
	return ok;
}

static signed char
watched_move_url(id self, SEL cmd, id from, id to, id *error)
{
	id mine = NULL;
	signed char ok = move_url(self, cmd, from, to, error != NULL ? error : &mine);

	return file_said("moveItemAtURL", ok, from, to, error != NULL ? *error : mine);
}

static signed char
watched_copy_url(id self, SEL cmd, id from, id to, id *error)
{
	id mine = NULL;
	signed char ok = copy_url(self, cmd, from, to, error != NULL ? error : &mine);

	return file_said("copyItemAtURL", ok, from, to, error != NULL ? *error : mine);
}

static signed char
watched_move_path(id self, SEL cmd, id from, id to, id *error)
{
	id mine = NULL;
	signed char ok = move_path(self, cmd, from, to, error != NULL ? error : &mine);

	return file_said("moveItemAtPath", ok, from, to, error != NULL ? *error : mine);
}

static signed char
watched_copy_path(id self, SEL cmd, id from, id to, id *error)
{
	id mine = NULL;
	signed char ok = copy_path(self, cmd, from, to, error != NULL ? error : &mine);

	return file_said("copyItemAtPath", ok, from, to, error != NULL ? *error : mine);
}

__attribute__((used)) static struct {
	const void *ours, *theirs;
} spawn_interpose __attribute__((section("__DATA,__interpose"))) = {
	(const void *)watched_spawn, (const void *)posix_spawn
};

/* Safari's QR detection in pictures (see hakios_app_init): "no alternate URL", "no QR code" */
static IMP alternate_url, qr_feature;

static id
no_alternate_url(__unused id self, __unused SEL selector, __unused id web_view, __unused id image, __unused void *info)
{
	return nil;
}

static id
no_qr_feature(__unused id self, __unused SEL selector, __unused id image)
{
	return nil;
}

/* Put ours in the place of a method, keeping the one that was there. */
static void
watch(const char *name, const char *selector, IMP ours, void *theirs)
{
	Class class = objc_getClass(name);
	Method method = class != NULL ? class_getInstanceMethod(class, sel_registerName(selector)) : NULL;

	if (method != NULL && method_getImplementation(method) != ours) {
		*(IMP *)theirs = method_setImplementation(method, ours);
	}
}

/*
 * Every Objective-C exception as it is thrown: its name, its reason and where it came from (an
 * application's crash report here keeps "abort() called" and nothing of the exception that did it).
 */
typedef id (*objc_exception_preprocessor)(id exception);
extern objc_exception_preprocessor objc_setExceptionPreprocessor(objc_exception_preprocessor fn);
static objc_exception_preprocessor previous_preprocessor;

static const char *
utf8_of(id object, const char *selector)
{
	id value = object ? ((id (*)(id, SEL))objc_msgSend)(object, sel_registerName(selector)) : NULL;

	if (value == NULL) {
		return "(none)";
	}
	const char *text = ((const char *(*)(id, SEL))objc_msgSend)(value, sel_registerName("UTF8String"));
	return text ? text : "(none)";
}

/*
 * The crash report's "Application Specific Information": ReportCrash reads the __crash_info section of
 * every image in the process (crashreporter_annotations_t). A sandboxed application can write to neither
 * the console nor a file of ours, but this reaches the report: the last few exceptions thrown.
 */
struct crashreporter_annotations {
	uint64_t version, message, signature_string, backtrace, message2, thread, dialog_mode, abort_cause;
};
__attribute__((section("__DATA,__crash_info"), used))
static struct crashreporter_annotations crash_info = { 5, 0, 0, 0, 0, 0, 0, 0 };

static void
crash_note(const char *text)
{
	size_t have = strlen(crash_text), add = strlen(text);

	if (have + add >= sizeof(crash_text)) {         /* (the oldest goes) */
		size_t drop = have + add - sizeof(crash_text) + 1;

		drop = drop < have ? drop : have;
		memmove(crash_text, crash_text + drop, have - drop + 1);
		have -= drop;
	}
	strlcat(crash_text, text, sizeof(crash_text));
	crash_info.message = (uint64_t)(uintptr_t)crash_text;
}

static id
thrown(id exception)
{
	char line[1200];
	void *frames[24];
	int n = snprintf(line, sizeof(line), "hakios: %s: exception %s: %s\n", who, utf8_of(exception, "name"),
	    utf8_of(exception, "reason"));

	say(line, (size_t)(n > 0 ? (n < (int)sizeof(line) ? n : (int)sizeof(line) - 1) : 0));
	crash_note(line + 8);                           /* (without "hakios: ") */
	int count = backtrace(frames, 24);
	for (int i = 0; i < count; i++) {
		Dl_info info;
		uintptr_t pc = (uintptr_t)frames[i];

		if (dladdr(frames[i], &info) && info.dli_fname != NULL) {
			const char *base = strrchr(info.dli_fname, '/');
			n = snprintf(line, sizeof(line), "hakios: %s:   %s + %#lx  %s\n", who, base ? base + 1 : info.dli_fname,
			    (unsigned long)(pc - (uintptr_t)info.dli_fbase), info.dli_sname ? info.dli_sname : "");
		} else {
			n = snprintf(line, sizeof(line), "hakios: %s:   %#lx\n", who, (unsigned long)(pc - slide));
		}
		say(line, (size_t)(n > 0 ? n : 0));
		if (i >= 2 && i < 14) {
			char *at = strstr(line, ":   ");      /* " IMAGE + OFFSET SYMBOL", short */

			crash_note(at != NULL ? at + 2 : line);
		}
	}
	return previous_preprocessor ? previous_preprocessor(exception) : exception;
}

/* the one that is not caught: noted once more, then whoever handled it before */
typedef void (*objc_uncaught_exception_handler)(id exception);
extern objc_uncaught_exception_handler objc_setUncaughtExceptionHandler(objc_uncaught_exception_handler fn);
static objc_uncaught_exception_handler previous_uncaught;

/*
 * An NSException that reached libc++abi's terminate handler without the Objective-C hooks seeing it:
 * its name, reason and the stack it was thrown from (callStackReturnAddresses), as IMAGE + OFFSET.
 */
static void
ns_exception_note(id exception)
{
	char line[1200];
	int n = snprintf(line, sizeof(line), "\nNSException %s: %s\nthrown from:", utf8_of(exception, "name"),
	    utf8_of(exception, "reason"));
	id stack = ((id (*)(id, SEL))objc_msgSend)(exception, sel_registerName("callStackReturnAddresses"));
	unsigned long count = stack != NULL ? ((unsigned long (*)(id, SEL))objc_msgSend)(stack, sel_registerName("count")) : 0;

	crash_note(line);
	say(line, (size_t)(n > 0 && n < (int)sizeof(line) ? n : 0));
	for (unsigned long i = 0; i < count && i < 24; i++) {
		id number = ((id (*)(id, SEL, unsigned long))objc_msgSend)(stack, sel_registerName("objectAtIndex:"), i);
		uintptr_t pc = ((uintptr_t (*)(id, SEL))objc_msgSend)(number, sel_registerName("unsignedLongValue"));
		Dl_info info;

		if (dladdr((void *)pc, &info) && info.dli_fname != NULL) {
			const char *base = strrchr(info.dli_fname, '/');
			n = snprintf(line, sizeof(line), "\n %s+%#lx %s", base ? base + 1 : info.dli_fname,
			    (unsigned long)(pc - (uintptr_t)info.dli_fbase), info.dli_sname ? info.dli_sname : "");
		} else {
			n = snprintf(line, sizeof(line), "\n %#lx", (unsigned long)(pc - slide));
		}
		crash_note(line);
		say(line, (size_t)(n > 0 && n < (int)sizeof(line) ? n : 0));
	}
	say("\n", 1);
}

static void
uncaught(id exception)
{
	char line[1200];

	snprintf(line, sizeof(line), "UNCAUGHT %s: %s\n", utf8_of(exception, "name"), utf8_of(exception, "reason"));
	crash_note(line);
	say(line, strlen(line));
	abort_with_reason(OS_REASON_OBJC_NS, 2, crash_text, 0);     /* (the report's "termination") */
}

__attribute__((constructor))
static void
hakios_app_init(void)
{
	static const int signals[] = { SIGTRAP, SIGABRT, SIGILL, SIGSEGV, SIGBUS, SIGSYS };
	struct sigaction action = { 0 };
	const char *name = getprogname();
	char line[200];
	size_t length = 0;
	int n;

	if (name == NULL) {
		return;
	}
	who = name;
	slide = (uintptr_t)_dyld_get_shared_cache_range(&length) - CACHE_BASE;
	/*
	 * An application's standard error goes nowhere here, and that is where the Swift runtime says
	 * what it is about to die of ("Fatal error: ..."), so it is pointed at the console.
	 */
	console = open("/dev/console", O_WRONLY);
	/*
	 * ... or, better, at a file that can be read afterwards: what reaches the console is seen by no one
	 * (it is not the kernel's message buffer). $TMPDIR/stderr.log, inside its data container, and the
	 * exit reason says where.
	 */
	char err_path[1024];
	size_t got = confstr(_CS_DARWIN_USER_TEMP_DIR, err_path, sizeof(err_path) - 16);
	int err_file = -1;
	if (got > 0 && got < sizeof(err_path) - 16) {
		strlcat(err_path, "/stderr.log", sizeof(err_path));
		err_file = open(err_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
	}
	if (err_file >= 0) {
		dup2(err_file, 2);
		close(err_file);
		crash_note("stderr: ");
		crash_note(err_path);
		crash_note("\n");
	} else if (console >= 0) {
		dup2(console, 2);
	}
	action.sa_sigaction = killed;
	action.sa_flags = SA_SIGINFO | SA_NODEFER | SA_RESETHAND;
	sigemptyset(&action.sa_mask);
	for (unsigned i = 0; i < sizeof(signals) / sizeof(signals[0]); i++) {
		sigaction(signals[i], &action, NULL);
	}
	previous_preprocessor = objc_setExceptionPreprocessor(thrown);
	n = snprintf(line, sizeof(line), "%s: libhakios.app loaded (uid %d)\n", name, (int)getuid());
	crash_note(line);
	/*
	 * CoreFoundation and UIKit put in their own preprocessor and uncaught handler as they start,
	 * which may be after this: both again once the main queue runs, after every initializer.
	 */
	dispatch_async(dispatch_get_main_queue(), ^{
		objc_exception_preprocessor now = objc_setExceptionPreprocessor(thrown);

		if (now != thrown) {
			previous_preprocessor = now;
		}
		previous_uncaught = objc_setUncaughtExceptionHandler(uncaught);
		crash_note("main queue: exception hooks in place\n");
	});
	setenv("OS_ACTIVITY_DT_MODE", "YES", 1);        /* (its os_log on standard error too, i.e. the console) */
	if (strcmp(name, "Sileo") == 0) {
		dispatch_async(dispatch_get_main_queue(), ^{ keep_to_the_repositories(); });
	}
	/*
	 * Safari looks for a QR code in the pictures of a page (-[TabDocument _webView:alternateURLFromImage:
	 * userInfo:] -> _SFQRCodeDetectionController -> -[BCSQRCodeParser _qrCodeFeatureFromImage:] ->
	 * +[CIDetector detectorOfType:...]), and CoreImage's context for that is an EAGL one
	 * (+[CIContext internalContextWithEAGLContext:options:]), which calls through a null pointer here:
	 * youtube.com crashed Safari every time (EXC_BAD_ACCESS at 0). So no picture has a QR code in it.
	 * Only these two in Safari: not the file and download watchers below.
	 */
	if (strcmp(name, "MobileSafari") == 0) {
		watch("TabDocument", "_webView:alternateURLFromImage:userInfo:", (IMP)no_alternate_url, &alternate_url);
		watch("BCSQRCodeParser", "_qrCodeFeatureFromImage:", (IMP)no_qr_feature, &qr_feature);
		n = snprintf(line, sizeof(line), "hakios: MobileSafari: QR detection in pictures off (%s, %s)\n",
		    alternate_url ? "TabDocument" : "TabDocument not found", qr_feature ? "BCSQRCodeParser" : "parser not loaded yet");
		say(line, (size_t)(n > 0 ? n : 0));
		return;
	}
	watch("UIApplication", "beginBackgroundTaskWithExpirationHandler:", (IMP)watched_begin_task, &begin_task);
	/*
	 * NSURLSessionTask alone: its subclasses inherit the very same method, and watching it twice
	 * would leave ours as the "original" of itself -- a call that never returns.
	 */
	watch("NSURLSessionTask", "resume", (IMP)watched_resume_task, &resume_task);
	watch("NSFileManager", "moveItemAtURL:toURL:error:", (IMP)watched_move_url, &move_url);
	watch("NSFileManager", "copyItemAtURL:toURL:error:", (IMP)watched_copy_url, &copy_url);
	watch("NSFileManager", "moveItemAtPath:toPath:error:", (IMP)watched_move_path, &move_path);
	watch("NSFileManager", "copyItemAtPath:toPath:error:", (IMP)watched_copy_path, &copy_path);
	n = snprintf(line, sizeof(line), "hakios: %s: started as uid %d (effective %d), watching for what kills it\n",
	    name, (int)getuid(), (int)geteuid());
	say(line, (size_t)(n > 0 ? n : 0));
}
