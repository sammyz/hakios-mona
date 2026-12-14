/*
 * bt_test: userland HCI / H4 / TTY / kqueue smoke test for hakios.bt_ios.c + hakios.bt.c.
 *
 * usage: bt_test [DEV] STEP...
 *   info        query HAKIOS_BT_GET_INFO (/dev/hakios-bt only)
 *   tty         exercise tcgetattr / cfmakeraw / tcsetattr / TIOCMGET / FIONREAD
 *   kqueue      verify EVFILT_READ wakeup across HCI_Reset
 *   reset       send HCI_Reset (0x0C03)
 *   ver         send HCI_Read_Local_Version_Information (0x1001) and decode
 *   bdaddr      send HCI_Read_BD_ADDR (0x1009) and print address
 *   vs          send a dummy Broadcom VS opcode (0xFC01) to verify kernel interception
 *   scan [S]    enable passive LE scan for S seconds (default 5) and print AD reports
 */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/event.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

struct hakios_bt_info {
	uint32_t attached;
	uint32_t powered;
	uint8_t  bd_addr[6];
	uint8_t  reserved[2];
	uint64_t tx_packets;
	uint64_t rx_packets;
	uint64_t vs_intercepted;
	uint64_t rx_dropped;
};

#define HAKIOS_BT_GET_INFO      _IOR('B', 1, struct hakios_bt_info)

static double
now_sec(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

static int
read_exact(int fd, uint8_t *dst, size_t need, double deadline)
{
	size_t got = 0;

	while (got < need) {
		double rem = deadline - now_sec();
		struct pollfd pfd = { .fd = fd, .events = POLLIN };
		int ms, rc;

		if (rem <= 0) {
			return -ETIMEDOUT;
		}
		ms = (int)(rem * 1000.0);
		if (ms < 1) {
			ms = 1;
		}
		rc = poll(&pfd, 1, ms);
		if (rc < 0) {
			if (errno == EINTR) {
				continue;
			}
			return -errno;
		}
		if (rc == 0) {
			return -ETIMEDOUT;
		}
		ssize_t n = read(fd, dst + got, need - got);
		if (n < 0) {
			if (errno == EINTR || errno == EAGAIN) {
				continue;
			}
			return -errno;
		}
		if (n == 0) {
			return -EIO;
		}
		got += (size_t)n;
	}
	return 0;
}

static int
read_h4_packet(int fd, uint8_t *pkt, size_t cap, double timeout_s)
{
	double deadline = now_sec() + timeout_s;
	size_t hdr_len, plen;
	int err;

	err = read_exact(fd, pkt, 1, deadline);
	if (err != 0) {
		return err;
	}
	switch (pkt[0]) {
	case 0x04: hdr_len = 2; break;          /* EVT: code(1) + plen(1) */
	case 0x02: hdr_len = 4; break;          /* ACL: handle(2) + dlen(2) */
	case 0x03: hdr_len = 3; break;          /* SCO: handle(2) + plen(1) */
	default:   return -EPROTO;
	}
	if (1 + hdr_len > cap) {
		return -ENOBUFS;
	}
	err = read_exact(fd, pkt + 1, hdr_len, deadline);
	if (err != 0) {
		return err;
	}
	plen = pkt[0] == 0x02 ? (size_t)(pkt[3] | (pkt[4] << 8)) : pkt[hdr_len];
	if (1 + hdr_len + plen > cap) {
		return -ENOBUFS;
	}
	if (plen > 0) {
		err = read_exact(fd, pkt + 1 + hdr_len, plen, deadline);
		if (err != 0) {
			return err;
		}
	}
	return (int)(1 + hdr_len + plen);
}

static int
send_cmd(int fd, uint16_t opcode, const uint8_t *params, uint8_t plen, uint8_t *evt, size_t cap)
{
	uint8_t cmd[260];
	ssize_t n;
	double deadline = now_sec() + 3.0;

	cmd[0] = 0x01;
	cmd[1] = (uint8_t)(opcode & 0xff);
	cmd[2] = (uint8_t)(opcode >> 8);
	cmd[3] = plen;
	if (plen > 0 && params != NULL) {
		memcpy(cmd + 4, params, plen);
	}
	n = write(fd, cmd, (size_t)(4 + plen));
	if (n != (ssize_t)(4 + plen)) {
		printf("bt_test: write cmd %#06x failed: %s\n", opcode, strerror(errno));
		return -1;
	}
	while (now_sec() < deadline) {
		int len = read_h4_packet(fd, evt, cap, deadline - now_sec());
		if (len < 0) {
			printf("bt_test: read evt for %#06x failed: %s\n", opcode, strerror(-len));
			return -1;
		}
		if (evt[0] == 0x04 && evt[1] == 0x0e && len >= 7 &&
		    (uint16_t)(evt[4] | (evt[5] << 8)) == opcode) {
			return len;
		}
	}
	printf("bt_test: timeout waiting Command Complete for %#06x\n", opcode);
	return -1;
}

static void
cmd_info(int fd)
{
	struct hakios_bt_info info;

	if (ioctl(fd, HAKIOS_BT_GET_INFO, &info) != 0) {
		printf("bt_test: HAKIOS_BT_GET_INFO failed: %s\n", strerror(errno));
		return;
	}
	printf("bt_test: attached=%u powered=%u bd_addr=%02x:%02x:%02x:%02x:%02x:%02x tx=%llu rx=%llu vs_intercepted=%llu drop=%llu\n",
	    info.attached, info.powered,
	    info.bd_addr[5], info.bd_addr[4], info.bd_addr[3],
	    info.bd_addr[2], info.bd_addr[1], info.bd_addr[0],
	    (unsigned long long)info.tx_packets, (unsigned long long)info.rx_packets,
	    (unsigned long long)info.vs_intercepted, (unsigned long long)info.rx_dropped);
}

static void
cmd_tty(int fd)
{
	struct termios t;
	int mbits = 0, avail = -1;

	if (tcgetattr(fd, &t) != 0) {
		printf("bt_test: tcgetattr failed: %s\n", strerror(errno));
		return;
	}
	cfmakeraw(&t);
	t.c_cflag |= CLOCAL | CREAD | CRTSCTS;
	cfsetspeed(&t, B115200);
	if (tcsetattr(fd, TCSANOW, &t) != 0) {
		printf("bt_test: tcsetattr failed: %s\n", strerror(errno));
		return;
	}
	if (ioctl(fd, TIOCMGET, &mbits) != 0 || ioctl(fd, FIONREAD, &avail) != 0) {
		printf("bt_test: TIOCMGET/FIONREAD failed: %s\n", strerror(errno));
		return;
	}
	printf("bt_test: tty OK (c_cflag=%#lx speed=%lu mbits=%#x fionread=%d)\n",
	    (unsigned long)t.c_cflag, (unsigned long)cfgetospeed(&t), mbits, avail);
}

static void
cmd_kqueue(int fd)
{
	int kq = kqueue();
	struct kevent chg, ev;
	uint8_t cmd[4] = { 0x01, 0x03, 0x0c, 0x00 };
	struct timespec ts = { .tv_sec = 2, .tv_nsec = 0 };
	uint8_t buf[64];

	if (kq < 0) {
		printf("bt_test: kqueue failed: %s\n", strerror(errno));
		return;
	}
	EV_SET(&chg, fd, EVFILT_READ, EV_ADD | EV_ONESHOT, 0, 0, NULL);
	if (kevent(kq, &chg, 1, NULL, 0, NULL) != 0) {
		printf("bt_test: kevent register failed: %s\n", strerror(errno));
		close(kq);
		return;
	}
	if (write(fd, cmd, sizeof(cmd)) != sizeof(cmd)) {
		printf("bt_test: write failed: %s\n", strerror(errno));
		close(kq);
		return;
	}
	int rc = kevent(kq, NULL, 0, &ev, 1, &ts);
	if (rc <= 0) {
		printf("bt_test: kevent wait rc=%d (%s)\n", rc, strerror(errno));
		close(kq);
		return;
	}
	int len = read_h4_packet(fd, buf, sizeof(buf), 1.0);
	printf("bt_test: kqueue EVFILT_READ fired (data=%ld, read=%d bytes, status=%#x)\n",
	    (long)ev.data, len, len >= 7 ? buf[6] : 0xff);
	close(kq);
}

static void
cmd_scan(int fd, double seconds)
{
	uint8_t evt[300];
	/* LE_Set_Scan_Parameters: passive(0), interval 0x0060, window 0x0030, own public(0), filter all(0) */
	static const uint8_t scan_params[7] = { 0x00, 0x60, 0x00, 0x30, 0x00, 0x00, 0x00 };
	uint8_t scan_en[2] = { 0x01, 0x01 };
	double deadline;
	int seen = 0;

	if (send_cmd(fd, 0x200b, scan_params, sizeof(scan_params), evt, sizeof(evt)) < 0 || evt[6] != 0) {
		printf("bt_test: LE_Set_Scan_Parameters failed (status %#x)\n", evt[6]);
		return;
	}
	if (send_cmd(fd, 0x200c, scan_en, sizeof(scan_en), evt, sizeof(evt)) < 0 || evt[6] != 0) {
		printf("bt_test: LE_Set_Scan_Enable(1) failed (status %#x)\n", evt[6]);
		return;
	}
	printf("bt_test: LE scanning for %.1f s...\n", seconds);
	deadline = now_sec() + seconds;
	while (now_sec() < deadline) {
		int len = read_h4_packet(fd, evt, sizeof(evt), deadline - now_sec());
		if (len == -ETIMEDOUT) {
			break;
		}
		if (len < 0) {
			printf("bt_test: scan read error: %s\n", strerror(-len));
			break;
		}
		if (evt[0] == 0x04 && evt[1] == 0x3e && len >= 14 && evt[3] == 0x02) {
			/* Legacy LE Advertising Report: evt[4]=num, [5]=type, [6]=addr_type, [7..12]=addr */
			uint8_t dlen = evt[13];
			int8_t rssi = (14 + dlen < len) ? (int8_t)evt[14 + dlen] : 0;
			seen++;
			if (seen <= 20) {
				printf("bt_test: LE adv %02x:%02x:%02x:%02x:%02x:%02x type=%u rssi=%d dlen=%u\n",
				    evt[12], evt[11], evt[10], evt[9], evt[8], evt[7], evt[6], rssi, dlen);
			}
		}
	}
	scan_en[0] = 0x00;
	send_cmd(fd, 0x200c, scan_en, sizeof(scan_en), evt, sizeof(evt));
	printf("bt_test: scan done, %d reports\n", seen);
}

int
main(int argc, char **argv)
{
	const char *dev = "/dev/hakios-bt";
	int argi = 1, fd;

	if (argc > 1 && argv[1][0] == '/') {
		dev = argv[1];
		argi = 2;
	}
	if (argi >= argc) {
		printf("usage: bt_test [/dev/...] info|tty|kqueue|reset|ver|bdaddr|vs|scan [secs]\n");
		return 1;
	}
	fd = open(dev, O_RDWR | O_NOCTTY);
	if (fd < 0) {
		printf("bt_test: open(%s) failed: %s\n", dev, strerror(errno));
		return 1;
	}

	for (; argi < argc; argi++) {
		const char *cmd = argv[argi];
		uint8_t evt[300];

		if (strcmp(cmd, "info") == 0) {
			cmd_info(fd);
		} else if (strcmp(cmd, "tty") == 0) {
			cmd_tty(fd);
		} else if (strcmp(cmd, "kqueue") == 0) {
			cmd_kqueue(fd);
		} else if (strcmp(cmd, "reset") == 0) {
			int n = send_cmd(fd, 0x0c03, NULL, 0, evt, sizeof(evt));
			printf("bt_test: HCI_Reset -> len=%d status=%#x\n", n, n >= 7 ? evt[6] : 0xff);
		} else if (strcmp(cmd, "ver") == 0) {
			int n = send_cmd(fd, 0x1001, NULL, 0, evt, sizeof(evt));
			if (n >= 15) {
				uint16_t rev = (uint16_t)(evt[8] | (evt[9] << 8));
				uint16_t vid = (uint16_t)(evt[11] | (evt[12] << 8));
				uint16_t sub = (uint16_t)(evt[13] | (evt[14] << 8));
				printf("bt_test: version status=%#x hci=%u rev=%#x lmp=%u mfg=%#06x sub=%#x\n",
				    evt[6], evt[7], rev, evt[10], vid, sub);
			}
		} else if (strcmp(cmd, "bdaddr") == 0) {
			int n = send_cmd(fd, 0x1009, NULL, 0, evt, sizeof(evt));
			if (n >= 13) {
				printf("bt_test: bdaddr status=%#x %02x:%02x:%02x:%02x:%02x:%02x\n",
				    evt[6], evt[12], evt[11], evt[10], evt[9], evt[8], evt[7]);
			}
		} else if (strcmp(cmd, "vs") == 0) {
			static const uint8_t dummy[6] = { 0x02, 0x52, 0x44, 0x57, 0x00, 0x02 };
			int n = send_cmd(fd, 0xfc01, dummy, sizeof(dummy), evt, sizeof(evt));
			printf("bt_test: VS 0xFC01 -> len=%d status=%#x\n", n, n >= 7 ? evt[6] : 0xff);
		} else if (strcmp(cmd, "scan") == 0) {
			double secs = (argi + 1 < argc) ? atof(argv[++argi]) : 5.0;
			cmd_scan(fd, secs > 0 ? secs : 5.0);
		} else {
			printf("bt_test: unknown step '%s'\n", cmd);
		}
	}

	close(fd);
	return 0;
}
