/** @file platform.h
 *
 * @brief The one place that knows about the hardware for shared-data safety.
 *
 * platform_critical_enter/exit mask interrupts. FreeRTOS runs single-core
 * here (SMP off, as in Lab 5), so with interrupts masked neither a task
 * switch (SysTick/PendSV) nor an ISR can run: a read-modify-write inside is
 * atomic with respect to both. Keep the protected sections a few
 * instructions long.
 *
 * Host unit tests (HOST_TEST) get no-op versions: they are single-threaded.
 */

#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

#ifndef HOST_TEST
#include "hardware/sync.h"
#endif

/* Saved interrupt state returned by platform_critical_enter(). */
typedef uint32_t platform_critical_t;

/*!
 * @brief Mask interrupts and return the previous interrupt state.
 *
 * @return The state to hand back to platform_critical_exit().
 */
static inline platform_critical_t
platform_critical_enter (void)
{
#ifdef HOST_TEST
    return (0u);
#else
    return (save_and_disable_interrupts());
#endif
}

/*!
 * @brief Restore the interrupt state saved by platform_critical_enter().
 *
 * @param[in] saved  The value platform_critical_enter() returned.
 */
static inline void
platform_critical_exit (platform_critical_t saved)
{
#ifdef HOST_TEST
    (void) saved;
#else
    restore_interrupts(saved);
#endif
}

#endif /* PLATFORM_H */

/*** end of file ***/
