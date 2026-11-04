/** @file imu.h
 *
 * @brief Buddy 4: IMU motion and terrain monitoring (task, every 20 ms).
 *
 * Chips detected automatically: LSM303DLHC (accel 0x19 + compass 0x1E; the
 * car's module), LSM303D (0x1D/0x1E, ID 0x49), MPU6050 (0x68/0x69).
 * Publishes a packed IMU status; posts EVT_HUMP / EVT_COLLISION events.
 */

#ifndef IMU_H
#define IMU_H

#include "packed.h"

void                imu_init(void);
void                imu_start_task(void);
packed_imu_status_t imu_get_status(void);
void                imu_request_zero(void);

#endif /* IMU_H */

/*** end of file ***/
