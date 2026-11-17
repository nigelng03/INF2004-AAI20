/** @file faults.h
 *
 * @brief One shared fault bitmask (motor stall, encoder, IMU, no echo,
 * WiFi/MQTT loss, line lost, off track): 8 bits instead of 8 variables.
 *
 * Any task or ISR may set or clear bits; every change is atomic (see
 * platform.h).
 */

#ifndef FAULTS_H
#define FAULTS_H

#include <stdbool.h>
#include "packed.h"

void                faults_set(packed_fault_mask_t bits);
void                faults_clear(packed_fault_mask_t bits);
void                faults_assign(packed_fault_mask_t bits, bool b_on);
packed_fault_mask_t faults_get(void);
bool                faults_any(packed_fault_mask_t bits);

#endif /* FAULTS_H */

/*** end of file ***/
