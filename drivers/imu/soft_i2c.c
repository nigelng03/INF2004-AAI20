#include "soft_i2c.h"
#include "hardware/gpio.h"
#include "pico/time.h"

static uint8_t g_sda, g_scl;
static uint32_t g_half_us;

static inline void release(uint8_t pin) { gpio_set_dir(pin, GPIO_IN); }
static inline void drive_low(uint8_t pin) { gpio_set_dir(pin, GPIO_OUT); }
static inline void delay(void) { busy_wait_us_32(g_half_us); }

static void scl_high(void) {
    release(g_scl);
    for (int i = 0; i < 100 && !gpio_get(g_scl); i++) {
        busy_wait_us_32(1);                       /* allow clock stretching */
    }
    delay();
}

void si2c_init(uint8_t sda, uint8_t scl, uint16_t khz) {
    g_sda = sda;
    g_scl = scl;
    g_half_us = 500u / (khz ? khz : 100u);
    if (g_half_us == 0) g_half_us = 1;
    const uint8_t pins[2] = {sda, scl};
    for (int i = 0; i < 2; i++) {
        gpio_init(pins[i]);
        gpio_put(pins[i], 0);                      /* output value is always 0 */
        gpio_pull_up(pins[i]);
        release(pins[i]);
    }
}

static void start(void) {
    release(g_sda);
    scl_high();
    drive_low(g_sda);
    delay();
    drive_low(g_scl);
    delay();
}

static void stop(void) {
    drive_low(g_sda);
    delay();
    scl_high();
    release(g_sda);
    delay();
}

static bool write_byte(uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        if ((b >> i) & 1u) release(g_sda); else drive_low(g_sda);
        delay();
        scl_high();
        drive_low(g_scl);
    }
    release(g_sda);                                /* ACK bit */
    delay();
    scl_high();
    bool ack = !gpio_get(g_sda);
    drive_low(g_scl);
    delay();
    return ack;
}

static uint8_t read_byte(bool ack) {
    uint8_t b = 0;
    release(g_sda);
    for (int i = 0; i < 8; i++) {
        delay();
        scl_high();
        b = (uint8_t)((b << 1) | (gpio_get(g_sda) ? 1u : 0u));
        drive_low(g_scl);
    }
    if (ack) drive_low(g_sda); else release(g_sda);
    delay();
    scl_high();
    drive_low(g_scl);
    release(g_sda);
    delay();
    return b;
}

bool si2c_probe(uint8_t addr) {
    start();
    bool ack = write_byte((uint8_t)(addr << 1));
    stop();
    return ack;
}

bool si2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    start();
    bool ok = write_byte((uint8_t)(addr << 1)) && write_byte(reg) && write_byte(value);
    stop();
    return ok;
}

bool si2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
    start();
    if (!write_byte((uint8_t)(addr << 1)) || !write_byte(reg)) {
        stop();
        return false;
    }
    start();                                       /* repeated start */
    if (!write_byte((uint8_t)((addr << 1) | 1u))) {
        stop();
        return false;
    }
    for (uint8_t i = 0; i < n; i++) {
        buf[i] = read_byte(i + 1 < n);
    }
    stop();
    return true;
}
