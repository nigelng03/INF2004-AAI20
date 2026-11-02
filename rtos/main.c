/*
 * main.c - robocar firmware (C + FreeRTOS, single core).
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
#include <stdio.h>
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

int main(void) {
    stdio_init_all();
    motion_init();
    ui_init();
    line_init();
    barcode_init();
    scanner_init();
    imu_init();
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
    for (;;) {}                                  /* not reached */
}

/* ---------------------------------------------------------------- safety hooks */
static void halt(const char *what, const char *detail, int line) {
    motion_emergency_stop();
    for (;;) {
        printf("FATAL: %s %s %d\n", what, detail ? detail : "", line);
        busy_wait_ms(1000);
    }
}

void robocar_assert_failed(const char *file, int line) {
    halt("assert", file, line);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)task;
    halt("stack overflow in task", name, 0);
}

void vApplicationMallocFailedHook(void) {
    halt("malloc failed", NULL, 0);
}
