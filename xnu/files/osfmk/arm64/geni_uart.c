/*
 * Polling GENI console candidate. Firmware must configure UART FIFO mode,
 * baud, clocks and pins before entry. No hardware routing has been validated.
 * Register offsets/one-byte TX sequence recovered from the prior candidate;
 * its GCC/TLMM writes and weak console overrides are deliberately omitted.
 */
#include "geni_uart.h"

#define GENI_STATUS           0x040
#define GENI_M_CLK_CFG        0x048
#define GENI_FW_REVISION      0x068
#define GENI_DMA_MODE         0x258
#define UART_TX_TRANS_LEN     0x270
#define GENI_M_CMD0           0x600
#define GENI_M_IRQ_STATUS     0x610
#define GENI_M_IRQ_CLEAR      0x618
#define GENI_TX_FIFO          0x700
#define M_CMD_ACTIVE          1u
#define M_CMD_DONE            1u
#define M_TX_WATERMARK        (1u << 30)
#define UART_START_TX         (1u << 27)
#define POLL_LIMIT            50000u

static uintptr_t geni_base;
static bool geni_failed;

static uint32_t
geni_read32(uintptr_t offset)
{
	uint32_t value = *(volatile uint32_t *)(geni_base + offset);
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile("dmb sy" ::: "memory");
#endif
	return value;
}

static void
geni_write32(uintptr_t offset, uint32_t value)
{
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile("dmb sy" ::: "memory");
#endif
	*(volatile uint32_t *)(geni_base + offset) = value;
#if defined(__arm64__) || defined(__aarch64__)
	__asm__ volatile("dmb sy" ::: "memory");
#endif
}

static bool
geni_wait(uintptr_t offset, uint32_t mask, bool set)
{
	for (unsigned int i = 0; i < POLL_LIMIT; i++) {
		if (((geni_read32(offset) & mask) != 0) == set) {
			return true;
		}
	}
	geni_failed = true;
	return false;
}

bool
geni_uart_prepare(uintptr_t base)
{
	geni_base = base;
	geni_failed = false;
	if (base == 0 || (base & 3) != 0) {
		geni_base = 0;
		return false;
	}
	/* Reject non-UART firmware, stopped serial clocks and DMA mode. */
	if (((geni_read32(GENI_FW_REVISION) >> 8) & 0xff) != 2 ||
	    !(geni_read32(GENI_M_CLK_CFG) & 1) ||
	    (geni_read32(GENI_DMA_MODE) & 1)) {
		geni_base = 0;
		return false;
	}
	return true;
}

void
geni_uart_init(void)
{
	/* Firmware state is retained, including on repeated serial_init calls. */
}

unsigned int
geni_uart_transmit_ready(void)
{
	/* The callback itself bounds polling; never strand the framework's loop. */
	return 1;
}

void
geni_uart_transmit_data(uint8_t c)
{
	if (!geni_base || geni_failed ||
	    !geni_wait(GENI_STATUS, M_CMD_ACTIVE, false)) {
		return;
	}
	geni_write32(UART_TX_TRANS_LEN, 1);
	geni_write32(GENI_M_IRQ_CLEAR, M_TX_WATERMARK | M_CMD_DONE);
	geni_write32(GENI_M_CMD0, UART_START_TX);
	if (!geni_wait(GENI_M_IRQ_STATUS, M_TX_WATERMARK, true)) {
		return;
	}
	/* Exactly one raw byte: pe_kprintf's serial_putc_crlf owns conversion. */
	geni_write32(GENI_TX_FIFO, c);
	geni_write32(GENI_M_IRQ_CLEAR, M_TX_WATERMARK);
	if (geni_wait(GENI_M_IRQ_STATUS, M_CMD_DONE, true)) {
		geni_write32(GENI_M_IRQ_CLEAR, M_CMD_DONE);
	}
}

/* shortcut: output only, add RX when input is assigned and validated. */
unsigned int geni_uart_receive_ready(void) { return 0; }
uint8_t geni_uart_receive_data(void) { return 0; }
