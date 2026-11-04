# Coding standard: BARR-C:2018

The firmware follows the **Barr Group Embedded C Coding Standard (BARR-C:2018)**,
as the course requires. This page says how it is applied, how it is checked, and
the few places where the code deliberately deviates (with the reason for each).

## How it is checked

- `sh tests/host/run_host_tests.sh` runs the unit tests and then
  `tools/barr_check.py`, which scans every team `.c`/`.h` file for the rules a
  script can check reliably. It must print `0 finding(s)`.
- Everything else (naming quality, comments, design rules) is checked in code
  review against the table below.
- New files start from `docs/templates/module.c` and `module.h` (rule 4.4).

| Rule | What the code does | Checked by |
|---|---|---|
| 1.1 C99 | C99 features throughout; see deviations D1 and D2 | review |
| 1.2 80 characters | every line at most 80 characters | script |
| 1.3 braces | braces on their own line, around every `if`/`else`/`for`/`while`/`switch` body | script |
| 1.4 parentheses | each operand of `&&` and `\|\|` is parenthesised unless a single name | script |
| 1.5 abbreviations | table in `docs/abbreviations.md` | review |
| 1.6 casts | every cast has a comment saying why its value fits | script |
| 1.7 keywords to avoid | no `auto`, `register`, `goto`, `continue` | script |
| 1.8 static/const/volatile | private functions and data `static`; shared data `volatile`; read-only tables `const` | review |
| 2.1 comment formats | `/* */` comments; no commented-out code | script + review |
| 2.2 comment content | `/** @file */` header in every file; a Doxygen `/*! @brief */` block before every function | review |
| 3.1 spaces | spaces around binary operators; `name (` only in a function definition | review |
| 3.2 alignment | declarations, struct members and assignment blocks aligned | review |
| 3.3 blank lines | one statement per line; blank lines around blocks; `/*** end of file ***/` | script + review |
| 3.4 / 3.5 indentation | 4 spaces, no tabs; `case` indented in `switch`, `break` aligned with `case` | script + review |
| 3.6 line endings | LF only, enforced by `.gitattributes` for every clone | script |
| 4.1 - 4.3 modules | one header per source file, include guards, file sections in the standard order (includes, macros, types, static data, private prototypes, public functions, private functions) | script + review |
| 5.1 type names | lowercase, `_t` suffix, public types prefixed with their module (`packed_line_status_t`, `ui_press_t`, ...) | review |
| 5.2 fixed-width integers | `uint8_t` ... `int32_t` everywhere; no `short`/`long`; see deviation D3 | script |
| 5.3 signed / unsigned | no signed bit-fields: signed values are stored as two's complement in unsigned fields (`packed_to_field` / `packed_sign_extend`); no bitwise operators on signed data; `u` suffix on unsigned constants | script + review |
| 5.4 floating point | `float32_t` / `float64_t` names; `f` suffix; no `==`/`!=` on floats; flash-loaded values checked with `isfinite()`; see deviation D4 | script |
| 5.5 structures | the packed `.raw` words never leave the processor; MQTT frames are packed with explicit shifts in `frame.c` | review |
| 5.6 booleans | `bool` from `stdbool.h`; conversions by comparison, not casts | review |
| 6.1 procedure names | lowercase, module prefix (`motion_turn`, `soft_i2c_read_regs`); see deviation D5 | review |
| 6.2 functions | all under 100 lines; prototypes in the header; private functions `static` | review |
| 6.3 macros | no function-like macros except `configASSERT` (FreeRTOS) and `CHECK` in the host tests, which needs `#COND` and `__LINE__` | review |
| 6.4 tasks | every task function ends in `_task` | script |
| 6.5 ISRs | every ISR ends in `_isr` and is `static`; see deviation D6 | review |
| 7.1 variable names | at least 3 characters, lowercase; prefixes `g_` global, `p_` pointer, `b_` boolean, `h_` handle, combined as `[g][p\|pp][b\|h]_` (`gb_busy`, `gh_events`, `gp_client`) | script |
| 7.2 initialisation | every variable initialised before use (the compiler's warnings are on) | compiler |
| 8.1 declarations | one variable per declaration | review |
| 8.2 conditionals | `if`/`else` nested at most two deep; every `else if` chain ends with `else` | review |
| 8.3 switch | every `switch` has a `default` | review |
| 8.4 loops | named constants as loop bounds; `for (;;)` for infinite loops; empty bodies hold a comment | script + review |
| 8.5 jumps | no `goto`, `abort()`, `exit()`, `setjmp()`, `longjmp()` | script |
| 8.6 equality | the constant on the left of `==` | script |

## Deviations (deliberate, with reasons)

| ID | Rule | Where | Why |
|---|---|---|---|
| D1 | 1.1a (C99) | `_Static_assert` in `packed.h`, `storage.c`, `frame.h` | C11 compile-time checks that every packed record fits one 32-bit word. The Pico SDK builds as C11 (`CMAKE_C_STANDARD 11`). |
| D2 | 1.1a (C99) | `__has_include` in `telemetry.c` | Compiles telemetry out when `wifi_secrets.h` (git-ignored) is missing, so nobody needs WiFi settings to build. GCC extension, standard in C23. |
| D3 | 5.2a (`int`) | `int main(void)`; the Pico SDK's `uint` in GPIO callbacks and PWM calls | Types fixed by the C standard and the SDK's function signatures. |
| D4 | 5.4a (avoid floats) | PID speed control, steering, trigonometry for pitch, heading and the obstacle profile | The RP2040 has fast software floating point and these algorithms were tuned on the car in floating point. Integer or fixed point is used wherever the value is stored or sent (all packed records and MQTT frames). |
| D5 | 6.1e (no capitals) | `vApplicationStackOverflowHook`, `vApplicationMallocFailedHook` in `main.c`; FreeRTOS calls such as `xTaskCreate` | Names fixed by FreeRTOS. |
| D6 | 6.5a (interrupt keyword) | `*_isr` functions | On the Cortex-M0+ an ISR is an ordinary C function. These handlers are called by the Pico SDK's GPIO interrupt dispatcher (`gpio_irq.c`), not placed in the vector table directly. |
| D7 | 7.1 (prefixes) | struct and union members, for example `.f.left_stall` | The rule covers variables. Members keep short field names so the bit layout reads like the data table. |
| D8 | all | `rtos/FreeRTOSConfig.h`, `rtos/lwipopts.h` | Configuration headers whose macro names are fixed by FreeRTOS and lwIP. The checker skips them. |
