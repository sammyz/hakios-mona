/* Firmware-configured, polling-only GENI console candidate. */
#ifndef _ARM64_GENI_UART_H_
#define _ARM64_GENI_UART_H_
#include <stdint.h>
#include <stdbool.h>

/* No physical addresses, clock programming or pin routing are assumed here. */
bool geni_uart_prepare(uintptr_t base);
void geni_uart_init(void);
unsigned int geni_uart_transmit_ready(void);
void geni_uart_transmit_data(uint8_t c);
unsigned int geni_uart_receive_ready(void);
uint8_t geni_uart_receive_data(void);
#endif
