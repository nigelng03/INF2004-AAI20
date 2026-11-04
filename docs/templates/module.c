/** @file module.c
 *
 * @brief One sentence on what the module is for.
 */

#include <stdbool.h>
#include <stdint.h>
#include "module.h"

#define MODULE_LIMIT 10u          /* Named constants, with units. */

static uint32_t g_count;          /* File-scope data: g_ prefix. */
static bool     gb_ready;

static void module_step(void);

/*!
 * @brief Set the module up.
 */
void
module_init (void)
{
    g_count  = 0u;
    gb_ready = true;
    module_step();
}

/*!
 * @brief Is the module ready?
 *
 * @return true once module_init() has run.
 */
bool
module_is_ready (void)
{
    return (gb_ready);
}

/*!
 * @brief A private helper: static, prototype above, body last.
 */
static void
module_step (void)
{
    if (g_count < MODULE_LIMIT)
    {
        g_count++;
    }
}

/*** end of file ***/
