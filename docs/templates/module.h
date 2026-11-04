/** @file module.h
 *
 * @brief One sentence on what the module is for.
 *
 * More detail: what owns which data, which task calls it, units.
 */

#ifndef MODULE_H
#define MODULE_H

#include <stdbool.h>
#include <stdint.h>

/* Public types: lowercase, module prefix, _t suffix. */
typedef struct
{
    uint32_t count;
} module_state_t;

void module_init(void);
bool module_is_ready(void);

#endif /* MODULE_H */

/*** end of file ***/
