#include "faults.h"
#include "platform.h"

static volatile fault_mask_t g_faults;

void faults_set(fault_mask_t bits) {
    critical_state_t s = critical_enter();     /* read-modify-write: protect it */
    g_faults = (fault_mask_t)(g_faults | bits);
    critical_exit(s);
}

void faults_clear(fault_mask_t bits) {
    critical_state_t s = critical_enter();
    g_faults = (fault_mask_t)(g_faults & (fault_mask_t)~bits);
    critical_exit(s);
}

void faults_assign(fault_mask_t bits, bool on) {
    if (on) {
        faults_set(bits);
    } else {
        faults_clear(bits);
    }
}

fault_mask_t faults_get(void) {
    return g_faults;
}

bool faults_any(fault_mask_t bits) {
    return (g_faults & bits) != 0;
}
