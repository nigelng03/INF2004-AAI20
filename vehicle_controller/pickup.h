/** @file pickup.h
 *
 * @brief Pick-up detection: stop the motors when the car is lifted off the
 * track (the end-of-demo signal). Pure C, host-tested.
 *
 * Lifted, the IR sensors see no surface, so all of them read dark (like the
 * black line, but every sensor at once). That alone also happens for a
 * moment on a hump, where the front lifts; the old check therefore ignored
 * darkness while the IMU said "on a ramp" - and a car picked up by hand is
 * nearly always tilted, so the pick-up stop never fired (track, 17 Nov).
 *
 * Now the car counts as picked up when every IR sensor is dark for
 *   - dark_ms, and the car is level or tilted more than any ramp
 *     (tilt_deg; a hump tilts it only a few degrees), or
 *   - max_dark_ms whatever the tilt (no hump keeps all sensors dark that
 *     long).
 */

#ifndef PICKUP_H
#define PICKUP_H

#include <stdbool.h>
#include <stdint.h>
#include "packed.h"

/* Pick-up detector state between samples. */
typedef struct
{
    uint32_t  dark_ms;       /* Dark this long (level / steep tilt).     */
    uint32_t  max_dark_ms;   /* Dark this long: picked up, any tilt.     */
    float32_t tilt_deg;      /* Tilt beyond any ramp.                    */
    bool      b_dark;        /* Every sensor dark at the last sample.    */
    uint32_t  dark_since_ms;
} pickup_t;

void pickup_init(pickup_t * p_pickup, uint32_t dark_ms, uint32_t max_dark_ms,
                 float32_t tilt_deg);
bool pickup_update(pickup_t * p_pickup, bool b_dark, bool b_on_ramp,
                   float32_t tilt_deg, uint32_t now_ms);

#endif /* PICKUP_H */

/*** end of file ***/
