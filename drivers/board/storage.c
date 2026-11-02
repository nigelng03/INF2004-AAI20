#include "storage.h"
#include <string.h>
#include "hardware/flash.h"
#include "pico/flash.h"

#define STORE_MAGIC   0x52434231u              /* "RCB1" */
#define STORE_OFFSET  (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

typedef struct {
    uint32_t magic;
    uint16_t size;
    uint16_t crc;
    stored_calibration_t data;
} record_t;
_Static_assert(sizeof(record_t) <= FLASH_PAGE_SIZE, "record must fit one flash page");

static uint16_t crc16(const uint8_t *p, uint32_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++ << 8);
        for (int i = 0; i < 8; i++)
            crc = (uint16_t)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
    }
    return crc;
}

bool storage_load(stored_calibration_t *out) {
    const record_t *r = (const record_t *)(XIP_BASE + STORE_OFFSET);
    if (r->magic != STORE_MAGIC || r->size != sizeof(stored_calibration_t)) return false;
    if (crc16((const uint8_t *)&r->data, sizeof r->data) != r->crc) return false;
    *out = r->data;
    return true;
}

static void do_write(void *param) {
    const uint8_t *page = param;
    flash_range_erase(STORE_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(STORE_OFFSET, page, FLASH_PAGE_SIZE);
}

bool storage_save(const stored_calibration_t *in) {
    static uint8_t page[FLASH_PAGE_SIZE];
    record_t r;
    memset(&r, 0, sizeof r);
    r.magic = STORE_MAGIC;
    r.size = sizeof(stored_calibration_t);
    r.data = *in;
    r.crc = crc16((const uint8_t *)&r.data, sizeof r.data);
    memset(page, 0xFF, sizeof page);
    memcpy(page, &r, sizeof r);
    /* flash_safe_execute stops interrupts (and the other core, if running) while
     * the flash is unavailable for code execution. */
    return flash_safe_execute(do_write, page, 500) == PICO_OK;
}
