/** @file main.h
 *
 * @brief Firmware entry point and the safety hooks shared with FreeRTOS.
 */

#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>

void main_assert_failed(char const * p_file, int32_t line);

#endif /* MAIN_H */

/*** end of file ***/
