/** @file soft_i2c.h
 *
 * @brief Bit-banged I2C master on any two GPIOs.
 *
 * Open-drain emulation: a line is either driven low or released as an
 * input; the module's pull-ups pull it high. Needed because the IMU cable
 * has SDA/SCL crossed relative to the RP2040's hardware I2C0 pins. Only the
 * IMU task uses it.
 */

#ifndef SOFT_I2C_H
#define SOFT_I2C_H

#include <stdbool.h>
#include <stdint.h>

void soft_i2c_init(uint8_t sda_pin, uint8_t scl_pin, uint16_t khz);
bool soft_i2c_probe(uint8_t address);
bool soft_i2c_write_reg(uint8_t address, uint8_t reg, uint8_t value);
bool soft_i2c_read_regs(uint8_t address, uint8_t reg, uint8_t * p_buf,
                        uint8_t count);

#endif /* SOFT_I2C_H */

/*** end of file ***/
