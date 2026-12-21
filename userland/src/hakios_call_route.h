/* SPDX-License-Identifier: BSD-2-Clause */
/* Where a cellular call's sound goes: said by the kernel, changed by the call screen's Speaker button
 * (userland/src/inject_call_route.m), followed by imsrtp_daemon. The idea and the button are the Redmi K40 port's. */
#ifndef HAKIOS_CALL_ROUTE_H
#define HAKIOS_CALL_ROUTE_H
#include <stdint.h>

#define HAKIOS_CALL_ROUTE_SYSCTL "kern.hakios.call_audio_route"

struct hakios_call_route {
	uint32_t generation;    /* counts the calls; 0: none has sound now */
	int32_t route;          /* 0 the earpiece, 1 the speaker */
};
#endif
