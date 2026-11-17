/** @file imu.h
 *
 * @brief Buddy 4: IMU motion and terrain monitoring (task, every 20 ms).
 *
 * Chips detected automatically: LSM303DLHC (accel 0x19 + compass 0x1E; the
 * car's module), LSM303D (0x1D/0x1E, ID 0x49), MPU6050 (0x68/0x69).
 * Publishes a packed IMU status and tilt; posts EVT_HUMP (humps under both
 * wheels and side ramps under one) and EVT_COLLISION events.
 */

#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include "packed.h"

void                imu_init(void);
void                imu_start_task(void);
packed_imu_status_t imu_get_status(void);
packed_imu_tilt_t   imu_get_tilt(void);
bool                imu_get_mag_mg(int16_t * p_mg);
bool                imu_heading_deg(float32_t * p_deg);
void                imu_start_log(void);
uint32_t            imu_get_log(uint32_t * p_tilt, int16_t * p_counts,
                                uint32_t max_count);
void                imu_request_zero(void);

#endif /* IMU_H */

/*** end of file ***/
