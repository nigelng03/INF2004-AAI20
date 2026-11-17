# Pin Layout

Cytron **ROBO PICO** carrier + **Raspberry Pi Pico WH** (RP2040). Every value below was
confirmed on the team's car with test scripts (2026-10-20 to 10-29). All pins are also
in `config/config.h`: change them there, nowhere else.

## Board-fixed (ROBO PICO)
| Function | GPIO | Notes |
|---|---|---|
| Motor 1 = LEFT wheel | GP8 (A) / GP9 (B) | PWM 2 kHz; both wheels spin forward with the current settings |
| Motor 2 = RIGHT wheel | GP10 (A) / GP11 (B) | |
| Button "GO" | GP20 | active low, internal pull-up |
| Button "CAL" | GP21 | active low |
| Buzzer | GP22 | PWM |
| 2x RGB LEDs (NeoPixel/WS2812) | GP18 | driven by PIO (`drivers/board/ws2812.pio`) |
| Servo port used (ultrasonic pan) | GP12 | 50 Hz, 500-2500 us |

## Grove ports (what is plugged where on our car)
| Grove | GPIOs | Device | Pin use |
|---|---|---|---|
| 1 | GP0 / GP1 | **IMU** (LSM303DLHC, board printed "GY-511") | **software I2C: SDA = GP1, SCL = GP0** (this cable has SDA/SCL crossed relative to hardware I2C0) |
| 2 | GP2 / GP3 | **Ultrasonic** (HC-SR04 type) | TRIG = GP3, ECHO = GP2 |
| 3 | GP4 / GP5 | Right wheel encoder (quadrature) | A = GP4, B = GP5 |
| 4 | GP16 / GP17 | Left wheel encoder (quadrature) | A = GP16, B = GP17; **counts backwards** -> `LEFT_ENCODER_REVERSED 1` |
| 5 | GP6 / GP26 | IR sensor **LEFT**, on the L-bracket (barcode reader) | A0 = GP26 (ADC0), read every 2 ms for barcodes. D0 = GP6, not used |
| 6 | GP26 / GP27 | IR sensor **MIDDLE** (line) | A0 = GP27 (ADC1). **Its D0 wire must stay unplugged**: Grove 5 and 6 share GP26 |
| 7 | GP7 / GP28 | IR sensor **RIGHT** (line) | A0 = GP28 (ADC2). D0 = GP7, not used |

The barcode and right sensors swapped Grove ports on 2026-11-04: through Grove 7
the barcode sensor saturated on white paper (white 184, thin bar 260), through
Grove 5 the same sensor at the same height reads thin bars (white 434, thin 1139,
thick 2441). The cause is not known.

"Left/right" = viewed from **behind** the car. The **front is the IR-sensor end**
(drive wheels at the board/IMU end, caster at the sensor end).

## If the IMU and ultrasonic are swapped back
They have been swapped twice already. Check with the USB console (`python tools/console.py s`:
IMU available? ultrasonic distance?) and set `config/config.h` to match:
- IMU on Grove 2: `IMU_SDA_GP 2`, `IMU_SCL_GP 3` (or crossed, depending on the cable).
- Ultrasonic on Grove 1: `TRIG_GP 1`, `ECHO_GP 0`.
