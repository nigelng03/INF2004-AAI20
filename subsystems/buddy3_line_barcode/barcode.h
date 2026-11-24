/** @file barcode.h
 *
 * @brief Buddy 3: barcode capture on the L-bracket IR sensor's analog
 * output, decoding (barcode_scan.c) and the letter -> command table.
 *
 * The task samples the sensor every BARCODE_SAMPLE_MS. When the reading
 * rises BARCODE_TRIGGER above the white level it starts a capture: each
 * reading is added to the bin of the current wheel-encoder count (0.32 mm),
 * so the capture is a picture of the barcode by distance, whatever the
 * speed. The capture ends BARCODE_END_COUNTS after the last dark reading
 * (or after BARCODE_QUIET_MS without one); it is then decoded
 * and, if it looked like a barcode, posted to the controller as an
 * EVT_BARCODE (single writer: this task). If the wheels did not turn
 * (a hand test where the car slides over the sheet), the readings are
 * binned by time instead, which only works for a steady push.
 */

#ifndef BARCODE_H
#define BARCODE_H

#include <stdbool.h>
#include <stdint.h>
#include "barcode_scan.h"
#include "packed.h"

#define BARCODE_LETTER_COUNT 26u  /* One action per letter A..Z. */

void             barcode_init(void);
void             barcode_start_task(void);
bool             barcode_busy(void);
bool             barcode_last_by_time(void);
uint8_t          barcode_last_number(void);
void             barcode_cancel(void);
bool             barcode_sensor_dark(void);
bool             barcode_raw_ready(uint8_t * p_number, uint16_t * p_count);
packed_barcode_raw_t const * barcode_raw_samples(void);
void             barcode_raw_release(void);
packed_nav_cmd_t barcode_command_for(packed_barcode_result_t const * p_result);
bool             barcode_set_letters(char const * p_letters);
void             barcode_get_letters(char * p_letters);
uint16_t         barcode_get_last(uint16_t * p_bins, uint16_t max_count,
                                  barcode_scan_result_t * p_scan,
                                  packed_barcode_result_t * p_result);

#endif /* BARCODE_H */

/*** end of file ***/
