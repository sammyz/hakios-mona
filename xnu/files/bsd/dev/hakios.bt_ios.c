/*
 * H4 / TTY / HCI bridge between iOS userland and the kernel Bluetooth controller driver
 * (hakios.bt.c).
 *
 * hakios.bt.c owns the physical WCN6750 bring-up on mona (power rails, GPIO 35 BT reset,
 * QUP1 SE5 UART at 0x00a94000, msbtfw12.mbn + msnv12.bin download, 3.2 Mbps + SIBS wake).
 * This file exposes the controller to iOS userland without letting Apple's Broadcom/Apple
 * stack touch raw UART framing or send Broadcom vendor-specific commands (OGF 0x3F) that
 * could collide with Qualcomm EDL/VS opcodes (0xFC00..0xFC1E) or disrupt SIBS/baudrate.
 *
 * Devices published in devfs (mode 0666, so mobile-UID daemons like BlueTool can open them):
 *   /dev/hakios-bt       minor 0: raw H4 stream + HAKIOS_BT_* ioctls (for bt_test / shims)
 *   /dev/uart.bluetooth  minor 1: POSIX serial/termios-compatible H4 endpoint
 *   /dev/cu.bluetooth    minor 2: POSIX callout serial/termios-compatible H4 endpoint
 *
 * All three share one H4 stream, kqueue-capable select/poll support (EVFILTID_SPEC via
 * cdevsw_setkqueueok + selrecord/selwakeup), and a 64 KiB RX ring (avoiding XNU's 1 KiB
 * TTYHOG cap in struct tty).
 *
 * Boot-args:
 *   bt_trace=1           log every HCI packet/ioctl summary (rate-limited)
 *   bt_pass_vs=1         forward OGF 0x3F vendor-specific commands to hakios.bt.c instead of
 *                        acknowledging them locally with synthetic Command Complete
 *   bt_soft_reset=1      handle HCI_Reset (0x0C03) locally without calling hakios.bt.c
 *   bt_spoof_vid=0x000f  rewrite Manufacturer_Name in HCI_Read_Local_Version_Information
 *                        (0x1001) responses (e.g. 0x000f Broadcom, 0x004c Apple; 0 = keep real)
 *   bt_loopback=1        answer basic HCI init/LE-scan commands locally when unattached
 */

#include <kern/locks.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/filio.h>
#include <sys/ioccom.h>
#include <sys/proc.h>
#include <sys/select.h>
#include <sys/systm.h>
#include <sys/termios.h>
#include <sys/ttycom.h>
#include <sys/uio.h>
#include <sys/vnode.h>

/* ---- Boundary shared with hakios.bt.c (declare the same in hakios.bt.c or a shared header) ---- */

struct hakios_bt_ios_ops {
	/* Send one complete H4 packet (pkt[0] = 0x01 CMD, 0x02 ACL, 0x03 SCO, 0x05 ISO). */
	bool    (*send_h4)(const uint8_t *pkt, uint32_t len);
	/* Optional controller power/reset hook for HAKIOS_BT_SET_POWER / reset. */
	void    (*set_power)(bool on);
	uint8_t bd_addr[6];
};

void hakios_bt_ios_init(void);
void hakios_bt_ios_attach(const struct hakios_bt_ios_ops *ops);
void hakios_bt_ios_rx_h4(const uint8_t *pkt, uint32_t len);

/* ---- Local ioctl interface (for /dev/hakios-bt and userland tools) ---- */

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
#define HAKIOS_BT_RESET_STREAM  _IO('B', 2)
#define HAKIOS_BT_SET_POWER     _IOW('B', 3, uint32_t)

/* ---- Constants & H4 framing ---- */

#define H4_CMD                  0x01
#define H4_ACL                  0x02
#define H4_SCO                  0x03
#define H4_EVT                  0x04
#define H4_ISO                  0x05

#define HCI_EVT_CMD_COMPLETE    0x0e
#define HCI_OP_RESET            0x0c03u
#define HCI_OP_SET_EVENT_MASK   0x0c01u
#define HCI_OP_READ_LOCAL_VER   0x1001u
#define HCI_OP_READ_LOCAL_CMDS  0x1002u
#define HCI_OP_READ_LOCAL_FEAT  0x1003u
#define HCI_OP_READ_BUF_SIZE    0x1005u
#define HCI_OP_READ_BD_ADDR     0x1009u
#define HCI_OP_LE_SET_EVT_MASK  0x2001u
#define HCI_OP_LE_READ_BUF_SIZE 0x2002u
#define HCI_OP_LE_READ_FEAT     0x2003u
#define HCI_OP_LE_SET_SCAN_PARM 0x200bu
#define HCI_OP_LE_SET_SCAN_EN   0x200cu

#define BT_RX_RING_SIZE         65536u
#define BT_MAX_PKT              2048u
#define BT_LOG_LIMIT            200u

static LCK_GRP_DECLARE(bt_ios_lck_grp, "hakios-bt-ios");
static LCK_MTX_DECLARE(bt_ios_lock, &bt_ios_lck_grp);

static const struct hakios_bt_ios_ops *bt_ops;
static bool bt_powered;
static uint8_t bt_bd_addr[6] = { 0x02, 0x52, 0x44, 0x57, 0x00, 0x02 }; /* loader fallback */

static uint8_t rx_ring[BT_RX_RING_SIZE];
static uint32_t rx_head, rx_tail;       /* byte indices; used = rx_tail - rx_head */
static struct selinfo rx_sel;

static uint8_t tx_pkt[BT_MAX_PKT];
static uint32_t tx_pos, tx_expected;

static struct user_termios bt_termios;
static int bt_modem_bits = TIOCM_DTR | TIOCM_RTS | TIOCM_CTS | TIOCM_CD;
static bool bt_excl;
static pid_t bt_excl_pid;
static unsigned bt_open_count;

static struct {
	uint64_t tx_packets;
	uint64_t rx_packets;
	uint64_t vs_intercepted;
	uint64_t rx_dropped;
} bt_stats;

static uint32_t opt_trace;
static uint32_t opt_pass_vs;
static uint32_t opt_soft_reset;
static uint32_t opt_spoof_vid;
static uint32_t opt_pass_le5;
static uint32_t opt_loopback;
static unsigned log_budget;

/*
 * bt_diag=1: what A2DP's dropouts need, without bt_trace's flood: the events the controller sends iOS
 * counted by code, every Flush Occurred (0x11) and link-mode change logged, the commands that set a
 * link's flush timeout, packet types and policy logged with their answers, and the ACL packets from iOS
 * counted by their packet-boundary flag (0: not automatically flushable, 2: flushable).
 * hakios_bt_ios_diag_summary() prints the counts (hakios.bt.c, every 10 s).
 */
static uint32_t opt_diag;
/*
 * bt_flush=N: Write Automatic Flush Timeout (0x0c28) from iOS goes to the controller with N slots of 0.625 ms
 * (0: never flush) in place of iOS's own. iOS's 60/200 ms suit Apple's Broadcom controllers; this Qualcomm
 * one then flushes about one A2DP packet in forty (bt_diag), and AirPods sound garbled. Unset: as iOS asks.
 */
static uint32_t opt_flush = 0xffffffffu;
static uint32_t diag_events[256], diag_acl_pb[4], diag_logged;
#define DIAG_LOG_LIMIT          600u

static bool
diag_watched(uint16_t opcode)
{
	switch (opcode) {
	case 0x0c27: case 0x0c28:               /* Read/Write Automatic Flush Timeout */
	case 0x0c08: case 0x0c5f:               /* Flush, Enhanced Flush */
	case 0x040f:                            /* Change Connection Packet Type */
	case 0x080d: case 0x080f:               /* Write Link Policy Settings, Write Default Link Policy */
	case 0x0803: case 0x0804:               /* Sniff Mode, Exit Sniff Mode */
	case 0x0807:                            /* QoS Setup */
	case 0x0c35:                            /* Host Number Of Completed Packets */
	case 0x1005:                            /* Read Buffer Size */
		return true;
	}
	return false;
}

static void
diag_tx(const uint8_t *pkt, uint32_t len)
{
	if (pkt[0] == 0x02 && len >= 3) {
		diag_acl_pb[(pkt[2] >> 4) & 3]++;
	} else if (pkt[0] == 0x01 && len >= 4 && diag_watched((uint16_t)(pkt[1] | pkt[2] << 8)) && diag_logged < DIAG_LOG_LIMIT) {
		char hex[3 * 12 + 1] = "";

		for (uint32_t i = 4; i < len && i < 4 + 12; i++) {
			snprintf(hex + 3 * (i - 4), 4, " %02x", pkt[i]);
		}
		diag_logged++;
		printf("bt_diag: iOS sends %#06x:%s\n", (unsigned)(pkt[1] | pkt[2] << 8), hex);
	}
}

static void
diag_rx(const uint8_t *pkt, uint32_t len)
{
	if (pkt[0] != 0x04 || len < 3) {
		return;
	}
	diag_events[pkt[1]]++;
	if (diag_logged >= DIAG_LOG_LIMIT) {
		return;
	}
	if (pkt[1] == 0x11 && len >= 5) {               /* Flush Occurred */
		diag_logged++;
		printf("bt_diag: FLUSH OCCURRED on handle %#x (controller)\n", (pkt[3] | pkt[4] << 8) & 0x0fff);
	} else if (pkt[1] == 0x39 && len >= 5) {        /* Enhanced Flush Complete */
		diag_logged++;
		printf("bt_diag: enhanced flush complete, handle %#x\n", (pkt[3] | pkt[4] << 8) & 0x0fff);
	} else if ((pkt[1] == 0x14 || pkt[1] == 0x1b || pkt[1] == 0x1d) && len >= 3) {
		char hex[3 * 8 + 1] = "";

		for (uint32_t i = 3; i < len && i < 3 + 8; i++) {
			snprintf(hex + 3 * (i - 3), 4, " %02x", pkt[i]);
		}
		diag_logged++;
		printf("bt_diag: event %#x (%s):%s\n", pkt[1], pkt[1] == 0x14 ? "mode change" : pkt[1] == 0x1b ? "max slots" :
		    "packet type changed", hex);
	} else if (pkt[1] == 0x0e && len >= 7 && diag_watched((uint16_t)(pkt[4] | pkt[5] << 8))) {
		char hex[3 * 8 + 1] = "";

		for (uint32_t i = 7; i < len && i < 7 + 8; i++) {
			snprintf(hex + 3 * (i - 7), 4, " %02x", pkt[i]);
		}
		diag_logged++;
		printf("bt_diag: controller answers %#06x: status %#x%s\n", (unsigned)(pkt[4] | pkt[5] << 8), pkt[6], hex);
	} else if (pkt[1] == 0x0f && len >= 7 && diag_watched((uint16_t)(pkt[5] | pkt[6] << 8))) {
		diag_logged++;
		printf("bt_diag: controller status for %#06x: %#x\n", (unsigned)(pkt[5] | pkt[6] << 8), pkt[3]);
	}
}

void hakios_bt_ios_diag_summary(void);
void
hakios_bt_ios_diag_summary(void)
{
	if (!opt_diag) {
		return;
	}
	printf("bt_diag: events to iOS: NOCP(0x13) %u, flush occurred(0x11) %u, mode change(0x14) %u, vendor(0xff) %u, "
	    "cmd complete %u, cmd status %u; ACL from iOS by PB flag: 0 %u, 1 %u, 2 %u, 3 %u\n", diag_events[0x13],
	    diag_events[0x11], diag_events[0x14], diag_events[0xff], diag_events[0x0e], diag_events[0x0f], diag_acl_pb[0],
	    diag_acl_pb[1], diag_acl_pb[2], diag_acl_pb[3]);
}

static inline uint32_t
rx_used_locked(void)
{
	return rx_tail - rx_head;
}

static inline uint32_t
rx_free_locked(void)
{
	return BT_RX_RING_SIZE - (rx_tail - rx_head);
}

/* Push one complete H4 packet into the RX ring (caller holds bt_ios_lock). */
static bool
rx_push_locked(const uint8_t *pkt, uint32_t len)
{
	if (len == 0 || len > rx_free_locked()) {
		bt_stats.rx_dropped++;
		return false;
	}
	for (uint32_t i = 0; i < len; i++) {
		rx_ring[(rx_tail + i) % BT_RX_RING_SIZE] = pkt[i];
	}
	rx_tail += len;
	bt_stats.rx_packets++;
	return true;
}

static void
rx_notify(void)
{
	wakeup(&rx_ring);
	selwakeup(&rx_sel);
}


/*
 * iOS's own UART path: bluetoothd's "POSIX" HCI driver (BT_HCI_TRANSPORT=H4:POSIX:NAME,SPEED) does not open
 * a tty: it opens a kernel control socket (PF_SYSTEM, SOCK_STREAM) named NAME, reads and sets its termios
 * with getsockopt/setsockopt(SYSPROTO_CONTROL, TIOCGETA/TIOCSETA), then writes H4 bytes to it and reads
 * H4 packets from it (NAME com.apple.uart.sk.bluetooth would want a Skywalk channel instead). Ours:
 * com.hakios.uart.bluetooth. Every packet from the controller also goes there while it is connected.
 */
#include <sys/kern_control.h>
#include <sys/kpi_mbuf.h>

static kern_ctl_ref bt_kctl_ref;
static volatile uint32_t bt_kctl_unit;          /* 0: nobody connected */
static uint64_t bt_kctl_sent, bt_kctl_dropped;

static void
kctl_deliver(const uint8_t *pkt, uint32_t len)
{
	uint32_t unit = bt_kctl_unit;

	if (unit == 0 || bt_kctl_ref == NULL) {
		return;
	}
	if (ctl_enqueuedata(bt_kctl_ref, unit, (void *)(uintptr_t)pkt, len, 0) == 0) {
		bt_kctl_sent++;
	} else {
		bt_kctl_dropped++;
	}
}

static void
rx_push_cc(uint16_t opcode, uint8_t status, const uint8_t *extra, uint32_t extra_len)
{
	uint8_t evt[260];
	uint32_t total = 7 + extra_len;

	if (total > sizeof(evt)) {
		return;
	}
	evt[0] = H4_EVT;
	evt[1] = HCI_EVT_CMD_COMPLETE;
	evt[2] = (uint8_t)(4 + extra_len);
	evt[3] = 1;                     /* Num_HCI_Command_Packets */
	evt[4] = (uint8_t)(opcode & 0xff);
	evt[5] = (uint8_t)(opcode >> 8);
	evt[6] = status;
	if (extra_len > 0 && extra != NULL) {
		memcpy(evt + 7, extra, extra_len);
	}
	lck_mtx_lock(&bt_ios_lock);
	rx_push_locked(evt, total);
	lck_mtx_unlock(&bt_ios_lock);
	rx_notify();
	kctl_deliver(evt, total);
}

static void
rx_flush_locked(void)
{
	rx_head = rx_tail = 0;
	tx_pos = tx_expected = 0;
}

/* ---- H4 packet boundary computation ---- */

/* Minimum bytes needed before payload length is known (including H4 indicator). */
static uint32_t
h4_header_len(uint8_t type)
{
	switch (type) {
	case H4_CMD: return 4;  /* type + opcode(2) + plen(1) */
	case H4_ACL: return 5;  /* type + handle(2) + dlen(2) */
	case H4_SCO: return 4;  /* type + handle(2) + plen(1) */
	case H4_ISO: return 5;  /* type + handle(2) + dlen(2) */
	default:     return 0;
	}
}

static uint32_t
h4_payload_len(const uint8_t *hdr)
{
	switch (hdr[0]) {
	case H4_CMD: return hdr[3];
	case H4_ACL: return (uint32_t)hdr[3] | ((uint32_t)hdr[4] << 8);
	case H4_SCO: return hdr[3];
	case H4_ISO: return ((uint32_t)hdr[3] | ((uint32_t)hdr[4] << 8)) & 0x3fffu;
	default:     return 0;
	}
}

/* Handle commands that are emulated locally (returns true if consumed). */
static bool
handle_local_cmd(const uint8_t *pkt, uint32_t len, const struct hakios_bt_ios_ops *ops)
{
	uint16_t opcode;
	uint8_t ogf;

	if (pkt[0] != H4_CMD || len < 4) {
		return false;
	}
	opcode = (uint16_t)(pkt[1] | (pkt[2] << 8));
	ogf = (uint8_t)(opcode >> 10);

	/* Intercept Apple/Broadcom vendor-specific opcodes (0xFC00..0xFFFF) so they never hit WCN6750. */
	if (ogf == 0x3f && !opt_pass_vs) {
		lck_mtx_lock(&bt_ios_lock);
		bt_stats.vs_intercepted++;
		lck_mtx_unlock(&bt_ios_lock);
		if (log_budget < BT_LOG_LIMIT) {
			log_budget++;
			printf("bt_ios: intercepted VS opcode %#06x (plen %u) -> synthetic OK\n",
			    opcode, pkt[3]);
		}
		{
			/*
			 * Apple's Broadcom code parses return parameters after the status ("AssertFail bcm_vsc.c:642 :
			 * ByteStream_NumReadBytesAvail(*pBs) >= 1"): 32 bytes, the first the command's own first parameter
			 * (Broadcom's sub-commands echo their sub-opcode), the rest zero
			 */
			uint8_t extra[32];

			bzero(extra, sizeof(extra));
			if (pkt[3] >= 1 && len >= 5) {
				extra[0] = pkt[4];
			}
			rx_push_cc(opcode, 0x00, extra, sizeof(extra));
		}
		return true;
	}

	/*
	 * Commands Apple's stack takes for granted and this controller does not have (it fails HCI initialization
	 * without them: "OI_HCICMD_WriteDefaultErroneousDataReporting (status=628)"): answered here, and claimed in
	 * the supported-commands mask (hakios_bt_ios_rx_h4)
	 */
	/*
	 * LE Set Host Feature (0x2074) and LE Set Default Subrate (0x207d): after these the Qualcomm controller
	 * refuses legacy scanning (LE Set Scan Parameters: 0x0c Command Disallowed), which is what Apple's stack
	 * then uses; they are answered here and never reach it (bt_pass_le5=1: they do)
	 */
	if ((opcode == 0x2074 || opcode == 0x207d) && !opt_pass_le5) {
		rx_push_cc(opcode, 0x00, NULL, 0);
		return true;
	}
	/*
	 * LE Read RF Path Compensation (0x204a): an "extended advertising" era command; once it has been seen the
	 * controller refuses the legacy advertising and scanning commands (0x2007, 0x200b: 0x0c) Apple's stack
	 * uses. Answered here: no compensation, transmit and receive
	 */
	if (opcode == 0x204a && !opt_pass_le5) {
		uint8_t zero[4] = { 0, 0, 0, 0 };

		rx_push_cc(opcode, 0x00, zero, sizeof(zero));
		return true;
	}
	if (opcode == 0x0c5b) {                 /* Write Default Erroneous Data Reporting */
		rx_push_cc(opcode, 0x00, NULL, 0);
		return true;
	}
	if (opcode == 0x0c5a) {                 /* Read Default Erroneous Data Reporting: disabled */
		uint8_t off = 0;

		rx_push_cc(opcode, 0x00, &off, 1);
		return true;
	}

	if (opcode == HCI_OP_RESET && (ops == NULL || opt_soft_reset || opt_loopback)) {
		lck_mtx_lock(&bt_ios_lock);
		rx_head = rx_tail = 0;
		lck_mtx_unlock(&bt_ios_lock);
		if (opt_trace && log_budget < BT_LOG_LIMIT) {
			log_budget++;
			printf("bt_ios: HCI_Reset -> synthetic OK (ops=%p)\n", (const void *)ops);
		}
		rx_push_cc(HCI_OP_RESET, 0x00, NULL, 0);
		return true;
	}

	if (ops != NULL && !opt_loopback) {
		return false;
	}

	/* Offline/loopback responses when hakios.bt.c is not attached or bt_loopback=1. */
	switch (opcode) {
	case HCI_OP_READ_LOCAL_VER: {
		uint8_t ver[8] = {
			11, 0x00, 0x00,         /* HCI 5.2 */
			11,                     /* LMP 5.2 */
			0x1d, 0x00,             /* Qualcomm (or spoofed below) */
			0x00, 0x00
		};
		if (opt_spoof_vid != 0) {
			ver[4] = (uint8_t)(opt_spoof_vid & 0xff);
			ver[5] = (uint8_t)((opt_spoof_vid >> 8) & 0xff);
		}
		rx_push_cc(opcode, 0x00, ver, sizeof(ver));
		return true;
	}
	case HCI_OP_READ_BD_ADDR: {
		uint8_t bd[6];

		lck_mtx_lock(&bt_ios_lock);
		memcpy(bd, bt_bd_addr, sizeof(bd));
		lck_mtx_unlock(&bt_ios_lock);
		rx_push_cc(opcode, 0x00, bd, sizeof(bd));
		return true;
	}
	case HCI_OP_READ_BUF_SIZE: {
		/* ACL len 1021, SCO len 255, ACL num 8, SCO num 8 */
		static const uint8_t buf[7] = { 0xfd, 0x03, 0xff, 0x08, 0x00, 0x08, 0x00 };
		rx_push_cc(opcode, 0x00, buf, sizeof(buf));
		return true;
	}
	case HCI_OP_LE_READ_BUF_SIZE: {
		/* LE ACL len 251, num 8 */
		static const uint8_t lebuf[3] = { 0xfb, 0x00, 0x08 };
		rx_push_cc(opcode, 0x00, lebuf, sizeof(lebuf));
		return true;
	}
	case HCI_OP_READ_LOCAL_FEAT: {
		/* LE Supported (byte 4 bit 6), BR/EDR Not Supported cleared, Simultaneous LE/BR/EDR */
		static const uint8_t feat[8] = { 0x00, 0x00, 0x00, 0x00, 0x60, 0x00, 0x00, 0x00 };
		rx_push_cc(opcode, 0x00, feat, sizeof(feat));
		return true;
	}
	case HCI_OP_LE_READ_FEAT: {
		static const uint8_t lefeat[8] = { 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
		rx_push_cc(opcode, 0x00, lefeat, sizeof(lefeat));
		return true;
	}
	case HCI_OP_READ_LOCAL_CMDS: {
		uint8_t cmds[64];
		bzero(cmds, sizeof(cmds));
		cmds[5] = 0xc0;         /* Reset, Set Event Mask */
		cmds[14] = 0xff;        /* Read Local Version/Commands/Features/Buffer/BD_ADDR */
		cmds[25] = 0xff;        /* LE commands */
		rx_push_cc(opcode, 0x00, cmds, sizeof(cmds));
		return true;
	}
	case HCI_OP_SET_EVENT_MASK:
	case HCI_OP_LE_SET_EVT_MASK:
	case HCI_OP_LE_SET_SCAN_PARM:
	case HCI_OP_LE_SET_SCAN_EN:
		rx_push_cc(opcode, 0x00, NULL, 0);
		return true;
	default:
		if (log_budget < BT_LOG_LIMIT) {
			log_budget++;
			printf("bt_ios: loopback/unattached cmd %#06x -> OK\n", opcode);
		}
		rx_push_cc(opcode, 0x00, NULL, 0);
		return true;
	}
}

static void
dispatch_tx_packet(const uint8_t *pkt, uint32_t len)
{
	const struct hakios_bt_ios_ops *ops;

	lck_mtx_lock(&bt_ios_lock);
	bt_stats.tx_packets++;
	ops = bt_ops;
	lck_mtx_unlock(&bt_ios_lock);

	if (opt_trace && log_budget < BT_LOG_LIMIT) {
		log_budget++;
		if (pkt[0] == H4_CMD && len >= 4 && (pkt[2] >> 2) == 0x08) {        /* LE commands: their parameters too */
			char hex[3 * 32 + 1] = "";

			for (uint32_t i = 4; i < len && i < 4 + 32; i++) {
				snprintf(hex + 3 * (i - 4), 4, " %02x", pkt[i]);
			}
			printf("bt_ios: TX CMD %#06x len %u:%s\n", (unsigned)(pkt[1] | (pkt[2] << 8)), len, hex);
		} else if (pkt[0] == H4_CMD && len >= 4) {
			printf("bt_ios: TX CMD %#06x len %u\n", (unsigned)(pkt[1] | (pkt[2] << 8)), len);
		} else {
			printf("bt_ios: TX type %#x len %u\n", pkt[0], len);
		}
	}

	if (opt_diag) {
		diag_tx(pkt, len);
	}
	if (handle_local_cmd(pkt, len, ops)) {
		return;
	}

	if (opt_flush != 0xffffffffu && pkt[0] == 0x01 && len >= 8 && pkt[1] == 0x28 && pkt[2] == 0x0c && pkt[3] == 4) {
		uint8_t rewritten[8];
		uint32_t slots = opt_flush > 0x07ff ? 0x07ff : opt_flush;

		memcpy(rewritten, pkt, 8);
		rewritten[6] = (uint8_t)slots;
		rewritten[7] = (uint8_t)(slots >> 8);
		if (opt_diag && diag_logged < DIAG_LOG_LIMIT) {
			diag_logged++;
			printf("bt_diag: flush timeout %u slots from iOS sent as %u (bt_flush)\n", (unsigned)(pkt[6] | pkt[7] << 8), slots);
		}
		if (ops != NULL && ops->send_h4 != NULL) {
			(void)ops->send_h4(rewritten, 8);
		}
		return;
	}

	if (ops != NULL && ops->send_h4 != NULL) {
		if (!ops->send_h4(pkt, len) && log_budget < BT_LOG_LIMIT) {
			log_budget++;
			printf("bt_ios: ops->send_h4 dropped packet (type %#x len %u)\n", pkt[0], len);
		}
	}
}

/* ---- Kernel driver boundary called by hakios.bt.c ---- */

void
hakios_bt_ios_attach(const struct hakios_bt_ios_ops *ops)
{
	bool nonzero_addr = false;

	lck_mtx_lock(&bt_ios_lock);
	bt_ops = ops;
	bt_powered = ops != NULL;
	if (ops != NULL) {
		for (unsigned i = 0; i < 6; i++) {
			if (ops->bd_addr[i] != 0) {
				nonzero_addr = true;
			}
		}
		if (nonzero_addr) {
			memcpy(bt_bd_addr, ops->bd_addr, sizeof(bt_bd_addr));
		}
	}
	lck_mtx_unlock(&bt_ios_lock);

	printf("bt_ios: controller %s (bd_addr %02x:%02x:%02x:%02x:%02x:%02x)\n",
	    ops != NULL ? "attached" : "detached",
	    bt_bd_addr[5], bt_bd_addr[4], bt_bd_addr[3], bt_bd_addr[2], bt_bd_addr[1], bt_bd_addr[0]);
}

void
hakios_bt_ios_rx_h4(const uint8_t *pkt, uint32_t len)
{
	uint8_t local[BT_MAX_PKT];

	if (pkt == NULL || len == 0 || len > sizeof(local)) {
		return;
	}
	memcpy(local, pkt, len);

	/* Qualcomm's controller log (ACL on handle 0xedc): not for iOS, which discards it anyway */
	if (local[0] == 0x02 && len >= 3 && ((local[1] | local[2] << 8) & 0x0fff) == 0x0edc) {
		return;
	}
	/* Read Local Supported Commands (0x1002): octet 18 bits 2/3, the erroneous-data-reporting pair (answered locally) */
	if (len >= 7 + 19 && local[0] == H4_EVT && local[1] == HCI_EVT_CMD_COMPLETE && local[4] == 0x02 &&
	    local[5] == 0x10 && local[6] == 0x00) {
		local[7 + 18] |= 0x0c;
	}

	/* Optionally spoof Manufacturer_Name in HCI_Read_Local_Version_Information (0x1001). */
	if (opt_spoof_vid != 0 && len >= 15 &&
	    local[0] == H4_EVT && local[1] == HCI_EVT_CMD_COMPLETE && local[2] >= 12 &&
	    local[4] == (HCI_OP_READ_LOCAL_VER & 0xff) &&
	    local[5] == (HCI_OP_READ_LOCAL_VER >> 8) && local[6] == 0x00) {
		local[11] = (uint8_t)(opt_spoof_vid & 0xff);
		local[12] = (uint8_t)((opt_spoof_vid >> 8) & 0xff);
	}

	if (opt_trace && log_budget < BT_LOG_LIMIT) {
		log_budget++;
		if (local[0] == H4_EVT && local[1] == HCI_EVT_CMD_COMPLETE && len >= 7) {
			printf("bt_ios: RX CC %#06x status %#x len %u\n", local[4] | local[5] << 8, local[6], len);
		} else if (local[0] == H4_EVT && local[1] == 0x0f && len >= 7) {
			printf("bt_ios: RX CS %#06x status %#x\n", local[5] | local[6] << 8, local[3]);
		} else {
			printf("bt_ios: RX type %#x evt/hdr %#x len %u\n", local[0], len > 1 ? local[1] : 0, len);
		}
	}

	if (opt_diag) {
		diag_rx(local, len);
	}
	lck_mtx_lock(&bt_ios_lock);
	rx_push_locked(local, len);
	lck_mtx_unlock(&bt_ios_lock);
	rx_notify();
	kctl_deliver(local, len);
}

/* ---- cdevsw operations (/dev/hakios-bt, /dev/uart.bluetooth, /dev/cu.bluetooth) ---- */

static int
bt_ios_open(dev_t dev, __unused int flags, __unused int devtype, struct proc *p)
{
	int err = 0;

	lck_mtx_lock(&bt_ios_lock);
	if (bt_excl && bt_excl_pid != proc_pid(p)) {
		err = EBUSY;
	} else {
		bt_open_count++;
	}
	lck_mtx_unlock(&bt_ios_lock);

	if (err == 0 && opt_trace && log_budget < BT_LOG_LIMIT) {
		char who[32] = "?";
		proc_selfname(who, sizeof(who));
		log_budget++;
		printf("bt_ios: open minor %d by %s\n", minor(dev), who);
	}
	return err;
}

static int
bt_ios_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	lck_mtx_lock(&bt_ios_lock);
	if (bt_open_count > 0) {
		bt_open_count--;
	}
	if (bt_open_count == 0) {
		bt_excl = false;
		bt_excl_pid = 0;
		tx_pos = tx_expected = 0;
	}
	lck_mtx_unlock(&bt_ios_lock);
	return 0;
}

static int
bt_ios_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	uint8_t tmp[512];
	int error = 0;
	bool moved = false;

	if (uio_resid(uio) <= 0) {
		return 0;
	}

	lck_mtx_lock(&bt_ios_lock);
	while (rx_used_locked() == 0) {
		if (ioflag & IO_NDELAY) {
			lck_mtx_unlock(&bt_ios_lock);
			return EWOULDBLOCK;
		}
		error = msleep(&rx_ring, &bt_ios_lock, PZERO | PCATCH, "hakios-bt", NULL);
		if (error != 0) {
			lck_mtx_unlock(&bt_ios_lock);
			return error;
		}
	}

	while (rx_used_locked() > 0 && uio_resid(uio) > 0) {
		uint32_t avail = rx_used_locked();
		uint32_t chunk = (uint32_t)uio_resid(uio);

		if (chunk > avail) {
			chunk = avail;
		}
		if (chunk > sizeof(tmp)) {
			chunk = sizeof(tmp);
		}
		for (uint32_t i = 0; i < chunk; i++) {
			tmp[i] = rx_ring[(rx_head + i) % BT_RX_RING_SIZE];
		}
		rx_head += chunk;
		lck_mtx_unlock(&bt_ios_lock);
		error = uiomove((caddr_t)tmp, (int)chunk, uio);
		lck_mtx_lock(&bt_ios_lock);
		if (error != 0) {
			break;
		}
		moved = true;
	}
	lck_mtx_unlock(&bt_ios_lock);
	return moved ? 0 : error;
}

static void
tx_bytes(const uint8_t *chunk, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		uint8_t ready_pkt[BT_MAX_PKT];
		uint32_t ready_len = 0;
		uint8_t b = chunk[i];

		lck_mtx_lock(&bt_ios_lock);
		if (tx_pos == 0) {
			uint32_t hlen = h4_header_len(b);

			if (hlen == 0) {
				if (log_budget < BT_LOG_LIMIT) {
					log_budget++;
					printf("bt_ios: unexpected H4 type byte %#02x; dropping\n", b);
				}
				lck_mtx_unlock(&bt_ios_lock);
				continue;
			}
			tx_pkt[tx_pos++] = b;
			tx_expected = hlen;
		} else {
			tx_pkt[tx_pos++] = b;
			if (tx_pos == h4_header_len(tx_pkt[0])) {
				uint32_t plen = h4_payload_len(tx_pkt);

				if (tx_pos + plen > BT_MAX_PKT) {
					if (log_budget < BT_LOG_LIMIT) {
						log_budget++;
						printf("bt_ios: oversized H4 pkt (%u bytes); resync\n", tx_pos + plen);
					}
					tx_pos = tx_expected = 0;
					lck_mtx_unlock(&bt_ios_lock);
					continue;
				}
				tx_expected = tx_pos + plen;
			}
			if (tx_pos == tx_expected) {
				ready_len = tx_pos;
				memcpy(ready_pkt, tx_pkt, ready_len);
				tx_pos = tx_expected = 0;
			}
		}
		lck_mtx_unlock(&bt_ios_lock);

		if (ready_len > 0) {
			dispatch_tx_packet(ready_pkt, ready_len);
		}
	}
}

static int
bt_ios_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint8_t chunk[256];
	int error = 0;

	while (uio_resid(uio) > 0) {
		uint32_t n = (uint32_t)uio_resid(uio);

		if (n > sizeof(chunk)) {
			n = sizeof(chunk);
		}
		error = uiomove((caddr_t)chunk, (int)n, uio);
		if (error != 0) {
			return error;
		}

		tx_bytes(chunk, n);
	}
	return 0;
}

static int
bt_ios_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int flag, struct proc *p)
{
	int error = 0;

	switch (cmd) {
	case FIONREAD:
		lck_mtx_lock(&bt_ios_lock);
		*(int *)data = (int)rx_used_locked();
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case TIOCEXCL:
		lck_mtx_lock(&bt_ios_lock);
		bt_excl = true;
		bt_excl_pid = proc_pid(p);
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case TIOCNXCL:
		lck_mtx_lock(&bt_ios_lock);
		bt_excl = false;
		bt_excl_pid = 0;
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case TIOCFLUSH: {
		int what = *(int *)data;
		lck_mtx_lock(&bt_ios_lock);
		if (what == 0 || (what & FREAD)) {
			rx_head = rx_tail = 0;
		}
		if (what == 0 || (what & FWRITE)) {
			tx_pos = tx_expected = 0;
		}
		lck_mtx_unlock(&bt_ios_lock);
		return 0;
	}

	case TIOCGETA_64:
		lck_mtx_lock(&bt_ios_lock);
		*(struct user_termios *)data = bt_termios;
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case TIOCSETA_64:
	case TIOCSETAW_64:
	case TIOCSETAF_64:
		lck_mtx_lock(&bt_ios_lock);
		bt_termios = *(const struct user_termios *)data;
		if (cmd == TIOCSETAF_64) {
			rx_head = rx_tail = 0;
		}
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case TIOCGETA_32: {
		struct termios32 *out = (struct termios32 *)data;
		lck_mtx_lock(&bt_ios_lock);
		out->c_iflag = (uint32_t)bt_termios.c_iflag;
		out->c_oflag = (uint32_t)bt_termios.c_oflag;
		out->c_cflag = (uint32_t)bt_termios.c_cflag;
		out->c_lflag = (uint32_t)bt_termios.c_lflag;
		memcpy(out->c_cc, bt_termios.c_cc, sizeof(out->c_cc));
		out->c_ispeed = (uint32_t)bt_termios.c_ispeed;
		out->c_ospeed = (uint32_t)bt_termios.c_ospeed;
		lck_mtx_unlock(&bt_ios_lock);
		return 0;
	}

	case TIOCSETA_32:
	case TIOCSETAW_32:
	case TIOCSETAF_32: {
		const struct termios32 *in = (const struct termios32 *)data;
		lck_mtx_lock(&bt_ios_lock);
		bt_termios.c_iflag = in->c_iflag;
		bt_termios.c_oflag = in->c_oflag;
		bt_termios.c_cflag = in->c_cflag;
		bt_termios.c_lflag = in->c_lflag;
		memcpy(bt_termios.c_cc, in->c_cc, sizeof(bt_termios.c_cc));
		bt_termios.c_ispeed = in->c_ispeed;
		bt_termios.c_ospeed = in->c_ospeed;
		if (cmd == TIOCSETAF_32) {
			rx_head = rx_tail = 0;
		}
		lck_mtx_unlock(&bt_ios_lock);
		return 0;
	}

	case TIOCMGET:
		lck_mtx_lock(&bt_ios_lock);
		*(int *)data = bt_modem_bits;
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case TIOCMSET:
		lck_mtx_lock(&bt_ios_lock);
		bt_modem_bits = (*(int *)data & ~(TIOCM_CTS | TIOCM_CD)) | TIOCM_CTS | TIOCM_CD;
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case HAKIOS_BT_GET_INFO: {
		struct hakios_bt_info *info = (struct hakios_bt_info *)data;
		if (minor(dev) != 0) {
			return ENOTTY;
		}
		bzero(info, sizeof(*info));
		lck_mtx_lock(&bt_ios_lock);
		info->attached = bt_ops != NULL;
		info->powered = bt_powered;
		memcpy(info->bd_addr, bt_bd_addr, sizeof(info->bd_addr));
		info->tx_packets = bt_stats.tx_packets;
		info->rx_packets = bt_stats.rx_packets;
		info->vs_intercepted = bt_stats.vs_intercepted;
		info->rx_dropped = bt_stats.rx_dropped;
		lck_mtx_unlock(&bt_ios_lock);
		return 0;
	}

	case HAKIOS_BT_RESET_STREAM:
		if (minor(dev) != 0) {
			return ENOTTY;
		}
		lck_mtx_lock(&bt_ios_lock);
		rx_flush_locked();
		lck_mtx_unlock(&bt_ios_lock);
		return 0;

	case HAKIOS_BT_SET_POWER: {
		uint32_t on = *(uint32_t *)data;
		const struct hakios_bt_ios_ops *ops;

		if (minor(dev) != 0) {
			return ENOTTY;
		}
		lck_mtx_lock(&bt_ios_lock);
		ops = bt_ops;
		bt_powered = on != 0;
		lck_mtx_unlock(&bt_ios_lock);
		if (ops != NULL && ops->set_power != NULL) {
			ops->set_power(on != 0);
		}
		return 0;
	}

	default:
		error = ENOTTY;
		break;
	}
	return error;
}

static int
bt_ios_select(__unused dev_t dev, int which, void *wql, struct proc *p)
{
	int ready = 0;

	switch (which) {
	case FREAD:
		lck_mtx_lock(&bt_ios_lock);
		ready = rx_used_locked() > 0 ? 1 : 0;
		/* Record unconditionally when wql != NULL so EVFILTID_SPEC stays attached across drain. */
		if (wql != NULL) {
			selrecord(p, &rx_sel, wql);
		}
		lck_mtx_unlock(&bt_ios_lock);
		return ready;
	case FWRITE:
		return 1;
	default:
		return 0;
	}
}

static const struct cdevsw bt_ios_cdevsw = {
	.d_open = bt_ios_open,
	.d_close = bt_ios_close,
	.d_read = bt_ios_read,
	.d_write = bt_ios_write,
	.d_ioctl = bt_ios_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_select = bt_ios_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_type = 0
};


/* ---- the kernel control (see kctl_deliver) ---- */
struct bt_user_termios {                /* a 64-bit process's struct termios: what TIOCGETA hands back (0x48 bytes) */
	uint64_t c_iflag, c_oflag, c_cflag, c_lflag;
	uint8_t  c_cc[20];
	uint8_t  pad[4];
	uint64_t c_ispeed, c_ospeed;
};
static struct bt_user_termios bt_kctl_termios = {
	.c_cflag = 0x00004b00,          /* CS8 | CREAD | CLOCAL | CRTSCTS-ish: what cfmakeraw leaves, 115200 below */
	.c_ispeed = 115200, .c_ospeed = 115200,
};

static errno_t
kctl_connect(__unused kern_ctl_ref ref, struct sockaddr_ctl *sac, __unused void **unitinfo)
{
	bt_kctl_unit = sac->sc_unit;
	printf("bt_ios: %s connected to com.hakios.uart.bluetooth (unit %u)\n", proc_best_name(current_proc()), sac->sc_unit);
	return 0;
}

static errno_t
kctl_disconnect(__unused kern_ctl_ref ref, u_int32_t unit, __unused void *unitinfo)
{
	if (bt_kctl_unit == unit) {
		bt_kctl_unit = 0;
	}
	printf("bt_ios: com.hakios.uart.bluetooth disconnected (unit %u; %llu packets in, %llu dropped)\n", unit,
	    bt_kctl_sent, bt_kctl_dropped);
	return 0;
}

static errno_t
kctl_send(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, mbuf_t m, __unused int flags)
{
	for (mbuf_t n = m; n != NULL; n = mbuf_next(n)) {
		if (mbuf_len(n) > 0) {
			tx_bytes((const uint8_t *)mbuf_data(n), (uint32_t)mbuf_len(n));
		}
	}
	mbuf_freem(m);
	return 0;
}

static errno_t
kctl_getopt(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, int opt, void *data, size_t *len)
{
	if ((uint32_t)opt == 0x40487413u && data != NULL && len != NULL) {     /* TIOCGETA (64-bit) */
		size_t n = *len < sizeof(bt_kctl_termios) ? *len : sizeof(bt_kctl_termios);

		memcpy(data, &bt_kctl_termios, n);
		*len = n;
		return 0;
	}
	if (opt_trace) {
		printf("bt_ios: kctl getopt %#x (len %zu): answered empty\n", (uint32_t)opt, len ? *len : 0);
	}
	if (data != NULL && len != NULL) {
		bzero(data, *len);
	}
	return 0;
}

static errno_t
kctl_setopt(__unused kern_ctl_ref ref, __unused u_int32_t unit, __unused void *unitinfo, int opt, void *data, size_t len)
{
	if (((uint32_t)opt & 0xffff) >= 0x7414 && ((uint32_t)opt & 0xffff) <= 0x7416 && data != NULL &&
	    len >= sizeof(bt_kctl_termios)) {                               /* TIOCSETA/W/F */
		memcpy(&bt_kctl_termios, data, sizeof(bt_kctl_termios));
		printf("bt_ios: kctl termios set: speed %llu cflag %#llx (the controller's UART stays as the kernel set it)\n",
		    bt_kctl_termios.c_ospeed, bt_kctl_termios.c_cflag);
		return 0;
	}
	if (opt_trace) {
		printf("bt_ios: kctl setopt %#x (len %zu): accepted\n", (uint32_t)opt, len);
	}
	return 0;
}

static void
kctl_register(void)
{
	struct kern_ctl_reg reg;
	errno_t error;

	bzero(&reg, sizeof(reg));
	strlcpy(reg.ctl_name, "com.hakios.uart.bluetooth", sizeof(reg.ctl_name));
	reg.ctl_flags = CTL_FLAG_REG_SOCK_STREAM;      /* bluetoothd: socket(PF_SYSTEM, SOCK_STREAM, ...); any user (it runs as mobile) */
	reg.ctl_sendsize = 64 * 1024;
	reg.ctl_recvsize = 64 * 1024;
	reg.ctl_connect = kctl_connect;
	reg.ctl_disconnect = kctl_disconnect;
	reg.ctl_send = kctl_send;
	reg.ctl_getopt = kctl_getopt;
	reg.ctl_setopt = kctl_setopt;
	error = ctl_register(&reg, &bt_kctl_ref);
	printf("bt_ios: kernel control com.hakios.uart.bluetooth: %s (%d)\n", error ? "NOT registered" : "registered", error);
}

void
hakios_bt_ios_init(void)
{
	int major;

	PE_parse_boot_argn("bt_trace", &opt_trace, sizeof(opt_trace));
	PE_parse_boot_argn("bt_diag", &opt_diag, sizeof(opt_diag));
	PE_parse_boot_argn("bt_flush", &opt_flush, sizeof(opt_flush));
	PE_parse_boot_argn("bt_pass_vs", &opt_pass_vs, sizeof(opt_pass_vs));
	PE_parse_boot_argn("bt_soft_reset", &opt_soft_reset, sizeof(opt_soft_reset));
	PE_parse_boot_argn("bt_spoof_vid", &opt_spoof_vid, sizeof(opt_spoof_vid));
	PE_parse_boot_argn("bt_loopback", &opt_loopback, sizeof(opt_loopback));
	PE_parse_boot_argn("bt_pass_le5", &opt_pass_le5, sizeof(opt_pass_le5));

	/* Default raw 8N1 RTS/CTS termios at 3.2 Mbps for serial-expecting daemons. */
	bzero(&bt_termios, sizeof(bt_termios));
	bt_termios.c_cflag = CS8 | CREAD | CLOCAL | CRTSCTS;
	bt_termios.c_cc[VMIN] = 1;
	bt_termios.c_cc[VTIME] = 0;
	bt_termios.c_ispeed = 3200000;
	bt_termios.c_ospeed = 3200000;

	major = cdevsw_add(-1, &bt_ios_cdevsw);
	if (major < 0) {
		printf("bt_ios: cdevsw_add failed\n");
		return;
	}
	if (cdevsw_setkqueueok(major, &bt_ios_cdevsw, 0) != 0) {
		printf("bt_ios: cdevsw_setkqueueok failed\n");
	}
	if (devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-bt") == NULL ||
	    devfs_make_node(makedev(major, 1), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "uart.bluetooth") == NULL ||
	    devfs_make_node(makedev(major, 2), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "cu.bluetooth") == NULL) {
		printf("bt_ios: devfs_make_node failed\n");
		return;
	}
	printf("bt_ios: /dev/hakios-bt, /dev/uart.bluetooth, /dev/cu.bluetooth ready (major %d)\n", major);
	kctl_register();
}
