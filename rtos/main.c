/** @file main.c
 *
 * @brief Robocar firmware entry point (C + FreeRTOS, single core).
 *
 * Tasks (priority high -> low):
 *   motion     5  PID wheel speed control every 20 ms        (Buddy 2)
 *   line       4  IR line sensing every 10 ms                (Buddy 3)
 *   control    4  vehicle state machine every 10 ms          (controller)
 *   scanner    3  ultrasonic obstacle watch every 60 ms      (Buddy 5)
 *   imu        3  tilt / hump / collision every 20 ms        (Buddy 4)
 *   barcode    2  decodes edges captured by an ISR           (Buddy 3)
 *   telemetry  1  WiFi + MQTT binary frames                  (Buddy 1)
 *   console    1  USB diagnostics: send "s" for a status snapshot
 * ISRs: encoders, barcode edges, ultrasonic echo (gpio_irq.c).
 * Nothing moves until GP20 is pressed (or an MQTT START command).
 */

#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include "barcode.h"
#include "console.h"
#include "controller.h"
#include "imu.h"
#include "line.h"
#include "motion.h"
#include "scanner.h"
#include "telemetry.h"
#include "ui.h"

#define HALT_REPEAT_MS 1000u

static void main_halt(char const * p_what, char const * p_detail,
                      int32_t line);

/*!
 * @brief Initialise the hardware, create every task, start FreeRTOS.
 *
 * @return Never returns. (The int return type is fixed by the C standard.)
 */
int
main (void)
{
    (void) stdio_init_all();
    motion_init();
    ui_init();
    line_init();
    barcode_init();
    scanner_init();
    imu_init();
    motion_set_heading_source(imu_heading_deg);   /* Compass turns. */
    controller_init();

    motion_start_task();
    line_start_task();
    controller_start_task();
    scanner_start_task();
    imu_start_task();
    barcode_start_task();
    telemetry_start_task();
    console_start_task();
    printf("robocar C/FreeRTOS firmware starting\n");
    vTaskStartScheduler();

    for (;;)
    {
        /* Not reached: the scheduler never returns. */
    }
}

/*!
 * @brief configASSERT failure: stop the motors and report forever.
 *
 * @param[in] p_file  The source file of the failed assertion.
 * @param[in] line    Its line number.
 */
void
main_assert_failed (char const * p_file, int32_t line)
{
    main_halt("assert", p_file, line);
}

/*!
 * @brief FreeRTOS hook (name fixed by FreeRTOS): a task overflowed its stack.
 *
 * @param[in] h_task  The task.
 * @param[in] p_name  Its name.
 */
void
vApplicationStackOverflowHook (TaskHandle_t h_task, char * p_name)
{
    (void) h_task;
    main_halt("stack overflow in task", p_name, 0);
}

/*!
 * @brief FreeRTOS hook (name fixed by FreeRTOS): out of heap memory.
 */
void
vApplicationMallocFailedHook (void)
{
    main_halt("malloc failed", NULL, 0);
}

/*!
 * @brief Stop the motors and print a fatal message once a second, forever.
 *
 * @param[in] p_what    What went wrong.
 * @param[in] p_detail  Extra detail (may be NULL).
 * @param[in] line      A line number, or 0.
 */
static void
main_halt (char const * p_what, char const * p_detail, int32_t line)
{
    motion_emergency_stop();

    for (;;)
    {
        printf("FATAL: %s %s %" PRId32 "\n", p_what,
               (NULL != p_detail) ? p_detail : "", line);
        busy_wait_ms(HALT_REPEAT_MS);
    }
}

/*** end of file ***/
