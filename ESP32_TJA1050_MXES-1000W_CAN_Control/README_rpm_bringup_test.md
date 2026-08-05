# MXES-1000W RPM Bring-Up Test (Single Driver, Speed Mode Only)

Simple bench test: type an RPM value, both motors on one driver spin
together at that speed, with live feedback printed. Built for the very
first CAN bring-up test — confirms wiring, protocol framing, and basic
closed-loop response before anything more complex.

## Hardware
ESP32 (GPIO17=TWAI TX, GPIO16=TWAI RX) → level shifter → TJA1050 → one
MXES-1000W driver. CAN bus 500kbps, 29-bit extended frames.
Driver RX ID `0x1801E600`, TX ID `0x1801E001` (factory defaults).

## How to Use
1. Flash, open Serial Monitor at 115200 baud.
2. Type an RPM value (e.g. `500` or `-500`) and press Enter. `0` stops.
3. Watch the feedback line: setpoint, fault code, temperature,
   motor-shaft RPM, wheel RPM (gear-corrected), bus voltage.

## Units
Input is **motor-shaft RPM**, sent directly as the raw CAN setpoint —
not wheel RPM. Wheel RPM is shown in feedback for reference, derived via
`GEAR_RATIO`.

> **Known issue in this specific file:** `GEAR_RATIO` here is `3.33`,
> an early bench estimate. This was later corrected to `5.0` after
> vendor confirmation and a proper tachometer cross-check — see the
> updated diagnostic tool / main driving stack for the corrected value.
> Don't trust `wheelRpm` readings from this file as accurate.

## What This Does NOT Do
- Both axes always move together, same sign — no differential control.
- Only ever sends `Data0=0xC3` (speed mode, both axes) — no mode
  switching. Includes a documentation comment listing all other Data0
  values, but doesn't let you actually select them from Serial Monitor.
- No comms-loss detection — if the driver goes silent, this file keeps
  showing the last received values with no indication anything's wrong.

## Safety
- `MAX_RPM_LIMIT=30000` is the CAN protocol's raw data-type range, **not**
  a verified safe physical max for this motor. Start low, increase
  gradually, stop at any sign of unusual noise, vibration, or heat.
- Confirm `SensorType` (Hall vs. encoder) is correctly set in the USB
  software before trusting these numbers as true closed-loop feedback —
  this code can't detect which sensor mode is active.

## Superseded By
This file was the first working bring-up test. It has since been
extended into a full interactive diagnostic tool (mode switching across
all documented Data0 values, corrected gear ratio, comms-loss detection)
and, separately, into the finalized multi-driver skid-steer driving
stack. Keep this file for reference/history, but use the newer tools for
anything beyond a first "does CAN work at all" check.
