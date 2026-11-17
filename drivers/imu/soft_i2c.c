/** @file soft_i2c.c
 *
 * @brief Bit-banged I2C master (open-drain emulation, clock stretching).
 */

#include "soft_i2c.h"
#include "hardware/gpio.h"
#include "pico/time.h"

#define DEFAULT_KHZ        100u
#define HALF_PERIOD_US_KHZ 500u     /* Half a period in us = 500 / kHz. */
#define STRETCH_MAX_US     100u     /* Longest clock stretch accepted.  */
#define BITS_PER_BYTE      8u
#define MSB_INDEX          7
#define READ_BIT           1u

static uint8_t  g_sda_pin;
static uint8_t  g_scl_pin;
static uint32_t g_half_us;

static void    soft_i2c_release(uint8_t pin);
static void    soft_i2c_drive_low(uint8_t pin);
static void    soft_i2c_delay(void);
static void    soft_i2c_scl_high(void);
static void    soft_i2c_start(void);
static void    soft_i2c_stop(void);
static bool    soft_i2c_write_byte(uint8_t byte);
static uint8_t soft_i2c_read_byte(bool b_ack);

/*!
 * @brief Set up the two pins as released (pulled-up) lines.
 *
 * @param[in] sda_pin  GPIO used as SDA.
 * @param[in] scl_pin  GPIO used as SCL.
 * @param[in] khz      Bus speed in kHz (0 = 100 kHz).
 */
void
soft_i2c_init (uint8_t sda_pin, uint8_t scl_pin, uint16_t khz)
{
    uint8_t const pins[] = {sda_pin, scl_pin};
    uint32_t      speed  = (0u != khz) ? khz : DEFAULT_KHZ;

    g_sda_pin = sda_pin;
    g_scl_pin = scl_pin;
    g_half_us = HALF_PERIOD_US_KHZ / speed;

    if (0u == g_half_us)
    {
        g_half_us = 1u;
    }

    for (uint32_t index = 0u; index < sizeof(pins); index++)
    {
        gpio_init(pins[index]);
        gpio_put(pins[index], false);       /* Output value is always 0. */
        gpio_pull_up(pins[index]);
        soft_i2c_release(pins[index]);
    }
}

/*!
 * @brief Check whether a device answers at an address.
 *
 * @param[in] address  7-bit I2C address.
 *
 * @return true if the device acknowledged.
 */
bool
soft_i2c_probe (uint8_t address)
{
    bool b_ack;

    soft_i2c_start();
    /* Cast: a 7-bit address shifted left by 1 fits 8 bits. */
    b_ack = soft_i2c_write_byte((uint8_t) (address << 1u));
    soft_i2c_stop();

    return (b_ack);
}

/*!
 * @brief Write one register.
 *
 * @param[in] address  7-bit I2C address.
 * @param[in] reg      Register number.
 * @param[in] value    Byte to write.
 *
 * @return true if every byte was acknowledged.
 */
bool
soft_i2c_write_reg (uint8_t address, uint8_t reg, uint8_t value)
{
    bool b_ok;

    soft_i2c_start();
    /* Cast: a 7-bit address shifted left by 1 fits 8 bits. */
    b_ok = (soft_i2c_write_byte((uint8_t) (address << 1u)))
           && (soft_i2c_write_byte(reg)) && (soft_i2c_write_byte(value));
    soft_i2c_stop();

    return (b_ok);
}

/*!
 * @brief Read consecutive registers.
 *
 * @param[in]  address  7-bit I2C address.
 * @param[in]  reg      First register number.
 * @param[out] p_buf    Receives count bytes.
 * @param[in]  count    Number of bytes to read.
 *
 * @return true if the device acknowledged the address and register.
 */
bool
soft_i2c_read_regs (uint8_t address, uint8_t reg, uint8_t * p_buf,
                    uint8_t count)
{
    bool b_ok;

    soft_i2c_start();
    /* Cast: a 7-bit address shifted left by 1 fits 8 bits. */
    b_ok = (soft_i2c_write_byte((uint8_t) (address << 1u)))
           && (soft_i2c_write_byte(reg));

    if (b_ok)
    {
        soft_i2c_start();                       /* Repeated start. */
        /* Cast: a 7-bit address shifted left, plus the read bit, fits. */
        b_ok = soft_i2c_write_byte((uint8_t) ((address << 1u) | READ_BIT));
    }

    if (b_ok)
    {
        for (uint8_t index = 0u; index < count; index++)
        {
            p_buf[index] = soft_i2c_read_byte((index + 1u) < count);
        }
    }

    soft_i2c_stop();

    return (b_ok);
}

/*!
 * @brief Let a line float high (input; the pull-up wins).
 *
 * @param[in] pin  The GPIO.
 */
static void
soft_i2c_release (uint8_t pin)
{
    gpio_set_dir(pin, GPIO_IN);
}

/*!
 * @brief Pull a line low (output, value 0).
 *
 * @param[in] pin  The GPIO.
 */
static void
soft_i2c_drive_low (uint8_t pin)
{
    gpio_set_dir(pin, GPIO_OUT);
}

/*!
 * @brief Wait half a bus period.
 */
static void
soft_i2c_delay (void)
{
    busy_wait_us_32(g_half_us);
}

/*!
 * @brief Release SCL and wait while a slave stretches the clock.
 */
static void
soft_i2c_scl_high (void)
{
    uint32_t waited_us = 0u;

    soft_i2c_release(g_scl_pin);

    while ((waited_us < STRETCH_MAX_US) && (!gpio_get(g_scl_pin)))
    {
        busy_wait_us_32(1u);
        waited_us++;
    }

    soft_i2c_delay();
}

/*!
 * @brief Send a START condition.
 */
static void
soft_i2c_start (void)
{
    soft_i2c_release(g_sda_pin);
    soft_i2c_scl_high();
    soft_i2c_drive_low(g_sda_pin);
    soft_i2c_delay();
    soft_i2c_drive_low(g_scl_pin);
    soft_i2c_delay();
}

/*!
 * @brief Send a STOP condition.
 */
static void
soft_i2c_stop (void)
{
    soft_i2c_drive_low(g_sda_pin);
    soft_i2c_delay();
    soft_i2c_scl_high();
    soft_i2c_release(g_sda_pin);
    soft_i2c_delay();
}

/*!
 * @brief Clock out one byte, MSB first, and read the ACK bit.
 *
 * @param[in] byte  The byte to send.
 *
 * @return true if the slave acknowledged.
 */
static bool
soft_i2c_write_byte (uint8_t byte)
{
    bool b_ack;

    for (int32_t bit = MSB_INDEX; bit >= 0; bit--)
    {
        /* Cast: bit is 0..7 here. */
        if (0u != ((byte >> (uint32_t) bit) & 1u))
        {
            soft_i2c_release(g_sda_pin);
        }
        else
        {
            soft_i2c_drive_low(g_sda_pin);
        }

        soft_i2c_delay();
        soft_i2c_scl_high();
        soft_i2c_drive_low(g_scl_pin);
    }

    soft_i2c_release(g_sda_pin);                /* ACK bit. */
    soft_i2c_delay();
    soft_i2c_scl_high();
    b_ack = !gpio_get(g_sda_pin);
    soft_i2c_drive_low(g_scl_pin);
    soft_i2c_delay();

    return (b_ack);
}

/*!
 * @brief Clock in one byte, MSB first, then send ACK or NACK.
 *
 * @param[in] b_ack  true = ACK (more bytes follow), false = NACK.
 *
 * @return The byte read.
 */
static uint8_t
soft_i2c_read_byte (bool b_ack)
{
    uint8_t byte = 0u;

    soft_i2c_release(g_sda_pin);

    for (uint32_t bit = 0u; bit < BITS_PER_BYTE; bit++)
    {
        soft_i2c_delay();
        soft_i2c_scl_high();
        /* Cast: the byte shifted left and the new bit fit 8 bits. */
        byte = (uint8_t) ((uint32_t) (byte << 1u)
                          | (gpio_get(g_sda_pin) ? 1u : 0u));
        soft_i2c_drive_low(g_scl_pin);
    }

    if (b_ack)
    {
        soft_i2c_drive_low(g_sda_pin);
    }
    else
    {
        soft_i2c_release(g_sda_pin);
    }

    soft_i2c_delay();
    soft_i2c_scl_high();
    soft_i2c_drive_low(g_scl_pin);
    soft_i2c_release(g_sda_pin);
    soft_i2c_delay();

    return (byte);
}

/*** end of file ***/
