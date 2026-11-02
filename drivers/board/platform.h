/*
 * platform.h - the one place that knows about the hardware for shared-data safety.
 *
 * critical_enter/exit mask interrupts. FreeRTOS runs single-core here (SMP off, as
 * in Lab 5), so with interrupts masked neither a task switch (SysTick/PendSV) nor
 * an ISR can run: a read-modify-write inside is atomic with respect to both.
 * Keep the protected sections a few instructions long.
 *
 * Host unit tests (HOST_TEST) get no-op versions: they are single-threaded.
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

#ifdef HOST_TEST
typedef uint32_t critical_state_t;
static inline critical_state_t critical_enter(void) { return 0; }
static inline void critical_exit(critical_state_t s) { (void)s; }
#else
#include "hardware/sync.h"
typedef uint32_t critical_state_t;
static inline critical_state_t critical_enter(void) { return save_and_disable_interrupts(); }
static inline void critical_exit(critical_state_t s) { restore_interrupts(s); }
#endif

#endif
