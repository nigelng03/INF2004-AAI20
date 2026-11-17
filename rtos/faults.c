/** @file faults.c
 *
 * @brief Shared fault bitmask. Every read-modify-write happens inside a
 * critical section, so a task and an ISR never lose each other's updates.
 */

#include "faults.h"
#include "platform.h"

static volatile packed_fault_mask_t g_faults;

/*!
 * @brief Set one or more fault bits.
 *
 * @param[in] bits  The fault bits to set (packed_fault_bit_t values OR-ed).
 */
void
faults_set (packed_fault_mask_t bits)
{
    platform_critical_t saved = platform_critical_enter();

    /* Cast: both operands are 8-bit masks, so the result fits 8 bits. */
    g_faults = (packed_fault_mask_t) (g_faults | bits);
    platform_critical_exit(saved);
}

/*!
 * @brief Clear one or more fault bits.
 *
 * @param[in] bits  The fault bits to clear.
 */
void
faults_clear (packed_fault_mask_t bits)
{
    platform_critical_t saved = platform_critical_enter();
    /* Cast: the inverted mask is cut back to the 8-bit mask type. */
    packed_fault_mask_t keep  = (packed_fault_mask_t) (~bits);

    /* Cast: AND of two 8-bit masks fits 8 bits. */
    g_faults = (packed_fault_mask_t) (g_faults & keep);
    platform_critical_exit(saved);
}

/*!
 * @brief Set the bits if b_on is true, otherwise clear them.
 *
 * @param[in] bits  The fault bits to change.
 * @param[in] b_on  true = set, false = clear.
 */
void
faults_assign (packed_fault_mask_t bits, bool b_on)
{
    if (b_on)
    {
        faults_set(bits);
    }
    else
    {
        faults_clear(bits);
    }
}

/*!
 * @brief Read the whole fault mask (one byte load: atomic).
 *
 * @return The current fault bits.
 */
packed_fault_mask_t
faults_get (void)
{
    return (g_faults);
}

/*!
 * @brief Check whether any of the given fault bits is set.
 *
 * @param[in] bits  The fault bits to test.
 *
 * @return true if at least one of them is set.
 */
bool
faults_any (packed_fault_mask_t bits)
{
    return (0u != (g_faults & bits));
}

/*** end of file ***/
