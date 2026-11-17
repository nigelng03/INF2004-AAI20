/** @file storage.c
 *
 * @brief Saves and loads the calibrations in the last 4 KB flash sector,
 * protected by a magic number, the record size and a CRC-16.
 */

#include <math.h>
#include <string.h>
#include "storage.h"
#include "hardware/flash.h"
#include "pico/flash.h"

#define STORE_MAGIC      0x52434232u      /* "RCB2": sensor cables */
                                          /* swapped 2026-11-04.   */
#define STORE_OFFSET     (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define CRC_INITIAL      0xFFFFu
#define CRC_POLYNOMIAL   0x1021u          /* CRC-16-CCITT. */
#define CRC_TOP_BIT      0x8000u
#define BITS_PER_BYTE    8u
#define FLASH_TIMEOUT_MS 500u
#define ERASED_BYTE      0xFFu

/* NOTE: the record is written and read by this same firmware build, so the
 * compiler's padding inside it is the same on both sides (BARR-C 5.5a).
 */
typedef struct
{
    uint32_t              magic;
    uint16_t              size;
    uint16_t              crc;
    storage_calibration_t data;
} storage_record_t;
_Static_assert(sizeof(storage_record_t) <= FLASH_PAGE_SIZE,
               "record must fit one flash page");

static uint16_t storage_crc16(uint8_t const * p_bytes, uint32_t length);
static void     storage_write_page(void * p_param);
static bool     storage_is_plausible(storage_calibration_t const * p_cal);

/*!
 * @brief Load the stored calibrations.
 *
 * @param[out] p_out  Filled with the stored values when they are valid.
 *
 * @return false if nothing valid is stored.
 */
bool
storage_load (storage_calibration_t * p_out)
{
    /* Cast: the flash is memory-mapped at XIP_BASE; the record was written
     * there by storage_save() with this exact layout.
     */
    storage_record_t const * p_record =
        (storage_record_t const *) (XIP_BASE + STORE_OFFSET);
    bool b_valid = false;

    if ((STORE_MAGIC == p_record->magic)
        && (sizeof(storage_calibration_t) == p_record->size))
    {
        /* Cast: a byte view of the stored data for the CRC. */
        uint16_t crc = storage_crc16((uint8_t const *) &p_record->data,
                                     sizeof(p_record->data));

        if ((crc == p_record->crc)
            && (storage_is_plausible(&p_record->data)))
        {
            *p_out  = p_record->data;
            b_valid = true;
        }
    }

    return (b_valid);
}

/*!
 * @brief Save the calibrations (erases and programs one flash sector).
 *
 * @param[in] p_in  The values to store.
 *
 * @return true if the flash write succeeded.
 */
bool
storage_save (storage_calibration_t const * p_in)
{
    static uint8_t   g_page[FLASH_PAGE_SIZE];
    storage_record_t record;

    memset(&record, 0, sizeof(record));
    record.magic = STORE_MAGIC;
    /* Cast: the record is a few dozen bytes, far below 65536. */
    record.size  = (uint16_t) sizeof(storage_calibration_t);
    record.data  = *p_in;
    /* Cast: a byte view of the data for the CRC. */
    record.crc   = storage_crc16((uint8_t const *) &record.data,
                                 sizeof(record.data));
    memset(g_page, ERASED_BYTE, sizeof(g_page));
    memcpy(g_page, &record, sizeof(record));

    /* flash_safe_execute stops interrupts (and the other core, if running)
     * while the flash is unavailable for code execution.
     */
    return (PICO_OK == flash_safe_execute(storage_write_page, g_page,
                                          FLASH_TIMEOUT_MS));
}

/*!
 * @brief CRC-16-CCITT over a byte buffer.
 *
 * @param[in] p_bytes  The data.
 * @param[in] length   Number of bytes.
 *
 * @return The CRC.
 */
static uint16_t
storage_crc16 (uint8_t const * p_bytes, uint32_t length)
{
    uint16_t crc = CRC_INITIAL;

    for (uint32_t index = 0u; index < length; index++)
    {
        /* Cast: a byte shifted left by 8 fits 16 bits. */
        crc ^= (uint16_t) (((uint16_t) p_bytes[index]) << BITS_PER_BYTE);

        for (uint32_t bit = 0u; bit < BITS_PER_BYTE; bit++)
        {
            if (0u != (crc & CRC_TOP_BIT))
            {
                /* Cast: the result is cut back to 16 bits by design. */
                crc = (uint16_t) ((uint16_t) (crc << 1u) ^ CRC_POLYNOMIAL);
            }
            else
            {
                /* Cast: the shift is cut back to 16 bits by design. */
                crc = (uint16_t) (crc << 1u);
            }
        }
    }

    return (crc);
}

/*!
 * @brief Erase the sector and program one page (runs with interrupts off).
 *
 * @param[in] p_param  The page buffer to program.
 */
static void
storage_write_page (void * p_param)
{
    /* Cast: flash_safe_execute passes back the page buffer it was given. */
    uint8_t const * p_page = (uint8_t const *) p_param;

    flash_range_erase(STORE_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(STORE_OFFSET, p_page, FLASH_PAGE_SIZE);
}

/*!
 * @brief Check that loaded floating-point values are usable (BARR-C 5.4b.v).
 *
 * @param[in] p_cal  The values read from flash.
 *
 * @return true if both motion values are finite and positive.
 */
static bool
storage_is_plausible (storage_calibration_t const * p_cal)
{
    return ((isfinite(p_cal->mm_per_count))
            && (isfinite(p_cal->track_width_mm))
            && (p_cal->mm_per_count > 0.0f)
            && (p_cal->track_width_mm > 0.0f));
}

/*** end of file ***/
