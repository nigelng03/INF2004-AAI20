# Requirements (summary)

Summarised from the course's *Student Briefing: Autonomous Robotic Car Challenge*, the
*Barcode & Line Specification* and the *Minimum-Bit Data Representation* change
requirement. The original PDFs are with the team; this is a working summary.

## Mission
An autonomous car that senses, decides, moves and reports as one dependable system:
1. **FOLLOW**: track the line reliably (Buddy 3)
2. **DECODE**: read navigation barcodes (Buddy 3)
3. **MEASURE**: detect and measure humps (Buddy 4, IMU)
4. **AVOID**: profile and bypass obstacles (Buddy 5, ultrasonic + servo)
5. **REPORT**: publish status and telemetry (Buddy 1, WiFi/MQTT)
plus Buddy 2 motion control (motors, encoders, PID, straight motion, turns) and a
shared vehicle controller. Assessed on: mission, navigation, perception, robustness,
engineering (software quality), integration (interfaces, teamwork), and demonstration
(clear evidence under test). Week 10 demonstration.

Buddy 5 demo metrics (A grade): 100 % obstacle detection, width error <= 10 %,
100 % correct side choice, 100 % line reacquisition, bypass < 3 s.

## Sensor roles from the brief
- LEFT + CENTRE IR: line detection. RIGHT IR: barcode reading (barcodes are on the
  RIGHT side of the line, in the direction of travel).
- **Our car differs**: the outer (barcode) sensor is on the LEFT bracket; line
  following uses MIDDLE + RIGHT. See `docs/hardware.md`.

## Track / barcode spec
- Line: black, **18 mm** wide, on white foam tiles (Cytron); figure-8 with two X-crossings,
  T-junction stubs, and ramps/humps.
- Barcode: **20 mm** gap from the line edge, about **141 mm** long (along the travel
  direction), so the barcode sensor must sit >= 29 mm from the line centre.
- Symbology: **Code 39**, confirmed by the course's `Barcode_Sample.pdf` (`*A*` and `*Z*`,
  wide = 3.0 x narrow, a large and a half-size print) and by decoding photos of the track sheets. The two
  sheets photographed on 2026-11-03 decode to `Y` and `A`; an earlier photo set was
  read as `Z`/`Y`. Both measured sheets are host tests ("track sheets").
- Format `*letter*`, letter **A-Z**: every letter must be read; only **A, B, C, D**
  have turning functions (course brief). The write-up's example table is used (A = left,
  B = right, C = straight, D = U-turn), set in `config/config.h` (`BARCODE_LETTER_*`);
  every other letter (for example `Y`) is reported but does not steer.

## Humps / side ramps
- Write-up: detect humps **using IMU data**, estimate their height **using IMU data**,
  and **report the highest hump peak** of the run. Buddy 4 also lists tilt detection
  and "climbing / descending hump" motion events.
- Team note (2026-11-04): the ramp sits **beside** the line, so only **one wheel**
  goes over it. The car (2 rear wheels + front ball) then rolls rather than pitches:
  lift = track x tan|roll| (exact for this layout, whatever the ball distance).
  Humps under both wheels are still measured from the pitch.

## Change requirement: Minimum-Bit Data Representation
- Every application field uses only the bits its valid range needs (C bit-fields or
  masks/shifts). Examples: a 1..5 value = 3 bits; up to 8 states = 3 bits.
- Faults (motor stall, encoder fault, IMU fault, no echo, WiFi loss, ...) = individual
  bits in one shared bitmask, not separate variables.
- Applies to motion/encoder data, line/barcode, obstacle, hump, vehicle/controller
  states, task<->task and ISR<->task data, queue messages, and MQTT payloads.
- MQTT uses compact binary fields, not text.
- Shared packed data must be accessed safely (no read-modify-write races; atomic
  access or synchronisation).
How this branch meets it: `docs/interfaces.md`.
