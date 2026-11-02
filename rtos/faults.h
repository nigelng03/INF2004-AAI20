/*
 * faults.h - one shared fault bitmask (motor stall, encoder, IMU, no echo,
 * Wi-Fi/MQTT loss, line lost, off track): 8 bits instead of 8 variables.
 * Any task or ISR may set/clear bits; changes are atomic (see platform.h).
 */
#ifndef FAULTS_H
#define FAULTS_H

#include <stdbool.h>
#include "packed.h"

void faults_set(fault_mask_t bits);
void faults_clear(fault_mask_t bits);
void faults_assign(fault_mask_t bits, bool on);   /* set if on, else clear */
fault_mask_t faults_get(void);                     /* one byte load: atomic */
bool faults_any(fault_mask_t bits);

#endif
