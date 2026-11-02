/*
 * soft_i2c.h - bit-banged I2C master on any two GPIOs (open-drain emulation:
 * a line is either driven low or released as an input; the module's pull-ups
 * pull it high). Needed because the IMU cable has SDA/SCL crossed relative to
 * the RP2040's hardware I2C0 pins. Only the IMU task uses it.
 */
#ifndef SOFT_I2C_H
#define SOFT_I2C_H

#include <stdbool.h>
#include <stdint.h>

void si2c_init(uint8_t sda, uint8_t scl, uint16_t khz);
bool si2c_probe(uint8_t addr);
bool si2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
bool si2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n);

#endif
