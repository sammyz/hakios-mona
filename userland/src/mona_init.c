/* Diagnostic PID1 for mona bring-up. No iOS or shell readiness claims. */
#include "mini.h"

#ifndef MONA_PID1_BUILD
#define MONA_PID1_BUILD "unknown"
#endif

/* Darwin arm64 ABI from bsd/sys/{termios,ttycom,filio}.h.
 * libmini does not expose termios/ioctl; keep definitions local. */
struct console_termios {
    unsigned long iflag, oflag, cflag, lflag;
    unsigned char cc[20];
    unsigned long ispeed, ospeed;
};
_Static_assert(sizeof(struct console_termios) == 72, "Darwin LP64 termios");
#define CONSOLE_GETA     0x40487413UL
#define CONSOLE_SETA     0x80487414UL
#define CONSOLE_NBIO     0x8004667eUL
#define CONSOLE_NONBLOCK 0x0004
#define ERR_INTR         4
#define ERR_AGAIN        35
#define WAIT_NOHANG      1

static struct console_termios saved_termios;
static int terminal_raw;
static unsigned reconnects;
static char command[64];
static unsigned used;
static int after_cr, overflow;

static int console_ioctl(unsigned long request, void *data)
{
    return (int)mini_syscall(SYS_ioctl, 0, (long)request, (long)data, 0, 0, 0);
}

static void terminal_setup(void)
{
    struct console_termios raw;
    terminal_raw = 0;
    if (console_ioctl(CONSOLE_GETA, &saved_termios) != 0) return;
    raw = saved_termios;
    raw.iflag = 0; /* Preserve CR/LF and disable software flow control. */
    raw.oflag = 0; /* This program emits CRLF itself. */
    /* Disable echo, canonical editing, signals and extended processing.
     * Preserve baud rate and hardware settings of the established console. */
    raw.lflag &= ~(0x7fUL | 0x80UL | 0x100UL | 0x400UL);
    raw.cc[16] = 0; /* VMIN */
    raw.cc[17] = 0; /* VTIME */
    if (console_ioctl(CONSOLE_SETA, &raw) == 0) terminal_raw = 1;
}

static int terminal_restore(void)
{
    return terminal_raw ? console_ioctl(CONSOLE_SETA, &saved_termios) : 0;
}

static int console_open(void)
{
    int input, output, off = 0;
    /* Separate open descriptions keep stdout blocking while stdin polls.
     * O_NONBLOCK also avoids waiting for carrier during early bring-up. */
    input = open("/dev/console", O_RDONLY | CONSOLE_NONBLOCK, 0);
    if (input < 0) return -1;
    output = open("/dev/console", O_WRONLY | CONSOLE_NONBLOCK, 0);
    if (output < 0) {
        close(input);
        return -1;
    }
    /* input/output may themselves be descriptors 0, 1 or 2 at boot. */
    if (dup2(input, 0) < 0 || dup2(output, 1) < 0 || dup2(output, 2) < 0) {
        if (input > 2) close(input);
        if (output > 2) close(output);
        return -1;
    }
    if (input > 2) close(input);
    if (output > 2) close(output);
    /* Only stdout/stderr share this description, not stdin. */
    if (mini_syscall(SYS_ioctl, 1, CONSOLE_NBIO, (long)&off, 0, 0, 0) != 0) {
        close(0); close(1); close(2);
        return -1;
    }
    terminal_setup();
    used = 0;
    after_cr = overflow = 0;
    return 0;
}

static void status(void)
{
    char args[1024];
    size_t size = sizeof(args) - 1;
    printf("MONA_PID1 build=%s pid=%d\r\n", MONA_PID1_BUILD, getpid());
    printf("console=/dev/console input=nonblocking tty_raw=%d reconnects=%u\r\n",
           terminal_raw, reconnects);
    if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) == 0) {
        args[size < sizeof(args) ? size : sizeof(args) - 1] = 0;
        printf("bootargs: %s\r\n", args);
    } else {
        printf("bootargs unavailable: errno=%d\r\n", errno);
    }
}

static void help(void)
{
    printf("status: PID/build/bootargs and console state\r\n"
           "help: this text; launchd: exec /sbin/launchd.ios as PID1\r\n"
           "Backspace/DEL: erase; Ctrl-U: clear; Ctrl-C: cancel\r\n"
           "Kernel serial=3 enables serial input/output. USB CDC-ACM or ADB\r\n"
           "requires a kernel transport feeding the console TTY.\r\n");
}

static void launchd(char **envp)
{
    char *args[] = { "/sbin/launchd.ios", NULL };
    int off = 0, on = 1, error;
    /* Never exec /sbin/launchd: this diagnostic may occupy that path. */
    if (getpid() != 1) {
        printf("launchd handoff requires PID1\r\n");
        return;
    }
    printf("Handing PID1 to %s\r\n", args[0]);
    if (terminal_restore() != 0) {
        printf("Cannot restore terminal mode: errno=%d\r\n", errno);
        return;
    }
    if (console_ioctl(CONSOLE_NBIO, &off) != 0) {
        printf("Cannot restore blocking stdin: errno=%d\r\n", errno);
        terminal_setup();
        return;
    }
    execve(args[0], args, envp);
    error = errno;
    if (console_ioctl(CONSOLE_NBIO, &on) != 0) {
        /* Do not enter a potentially blocking read after a failed exec.
         * EBADF makes the main loop reopen and configure the console. */
        close(0);
        printf("Cannot restore nonblocking stdin; reconnecting\r\n");
        return;
    }
    terminal_setup();
    printf("launchd handoff failed: errno=%d (%s)\r\n", error, strerror(error));
}

static void dispatch(char **envp)
{
    char *start = command;
    command[used] = 0;
    while (*start == ' ' || *start == '\t') ++start;
    while (used && (command[used - 1] == ' ' || command[used - 1] == '\t'))
        command[--used] = 0;
    if (overflow) printf("Command too long; discarded.\r\n");
    else if (strcmp(start, "status") == 0) status();
    else if (strcmp(start, "help") == 0) help();
    else if (strcmp(start, "launchd") == 0) launchd(envp);
    else if (*start) printf("Unknown command. Type help.\r\n");
}

static void console_character(unsigned char ch, char **envp)
{
    if (ch == '\n' && after_cr) {
        after_cr = 0;
        return;
    }
    after_cr = (ch == '\r');
    if (ch == '\r' || ch == '\n') {
        printf("\r\n");
        dispatch(envp);
        used = 0;
        overflow = 0;
        printf("mona> ");
    } else if (ch == 3 || ch == 21) {
        used = 0;
        overflow = 0;
        printf("\r\nmona> ");
    } else if (ch == 8 || ch == 127) {
        if (used && !overflow) {
            --used;
            if (terminal_raw) printf("\b \b");
        }
    } else if (ch >= 32 && ch < 127) {
        if (used + 1 < sizeof(command) && !overflow) {
            command[used++] = (char)ch;
            if (terminal_raw) printf("%c", ch);
        } else {
            /* Discard whole line rather than execute a truncated prefix. */
            if (!overflow) printf("\a");
            overflow = 1;
        }
    }
}

int main(int argc, char **argv, char **envp)
{
    int connected = 0;
    (void)argc; (void)argv;
    mkdir("/dev", 0755);
    /* Already mounted devfs is fine; opening the console is the actual check. */
    mount("devfs", "/dev", 0, NULL);
    /* Stay alive as PID1, including before the transport becomes available. */
    for (;;) {
        unsigned char ch;
        ssize_t n;
        int child_status;
        if (!connected) {
            if (console_open() < 0) {
                usleep(1000000);
                continue;
            }
            connected = 1;
            status();
            printf("Mona diagnostic console; type help.\r\nmona> ");
        }
        /* Reap adopted children without blocking the command loop. */
        wait4(-1, &child_status, WAIT_NOHANG, NULL);
        n = read(0, &ch, 1);
        if (n == 1) {
            console_character(ch, envp);
        } else if (n < 0 && errno != ERR_INTR && errno != ERR_AGAIN) {
            printf("Console read failed: errno=%d; retrying\r\n", errno);
            terminal_restore();
            close(0); close(1); close(2);
            connected = 0;
            ++reconnects;
            usleep(1000000);
        } else {
            /* VMIN=0 can return zero for no data. Poll at most 50 Hz while
             * idle; neither zero nor EAGAIN should spin or terminate PID1. */
            usleep(20000);
        }
    }
}
