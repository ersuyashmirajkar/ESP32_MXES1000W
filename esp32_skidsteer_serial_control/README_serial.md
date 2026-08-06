# ESP32 Skid-Steer Serial Motor Controller

Firmware for a 4-wheel skid-steer robot, driven by two MXES-1000W dual-axis
BLDC motor drivers over CAN, controlled directly via **Serial Monitor** —
no RC receiver involved. This is the serial-only variant of the skid-steer
stack; see `esp32_skidsteer_rc_control.ino` / its README for the RC-driven
version.

---

## 1. What This Does

Type a linear velocity (m/s) and angular velocity (rad/s) into Serial
Monitor. The code runs standard differential-drive kinematics to get a
target **wheel RPM** for each side, ramps toward that target smoothly,
converts to motor-shaft RPM via the gearbox ratio, and sends CAN speed
commands to two MXES-1000W drivers (4 motors total — front axle + rear
axle).

---

## 2. Hardware

### Components
- ESP32 DevKit V1
- 2× MXES-1000W dual-axis BLDC driver (CAN control)
- 4× geared hub motor (Hall sensor feedback, on the motor shaft, before
  the gearbox)
- CAN transceiver: TJA1050 (5V part)
- Bidirectional logic level shifter (3.3V ↔ 5V), for the CAN TX/RX lines
  between the ESP32 and the TJA1050
- 120Ω termination resistors ×2 (one at each physical end of the CAN bus)

**No RC receiver is used in this variant.** GPIO15 (used for SBUS in the
RC variant) is free.

### Wiring

```
ESP32 GPIO17 (TWAI TX) -> level shifter LV1 -> HV1 -> TJA1050 pin1 (TXD)
ESP32 GPIO16 (TWAI RX) <- level shifter LV2 <- HV2 <- TJA1050 pin4 (RXD)
```
- TJA1050 pin 8 (S) tied to GND (normal/high-speed mode)
- TJA1050 pin 3 (VCC) to a regulated 5V supply; pin 2 (GND) to system ground
- TJA1050 CANH/CANL → shared CAN bus → both drivers' CANH/CANL
- 120Ω termination at the **two physical ends of the bus only**, not one
  per driver

**CAN bus — both drivers share one physical bus, distinguished by unique
CAN IDs** (reprogrammed via each driver's USB programmer software,
independently, before connecting them together):

| Driver | Motors | Receive ID | Transmit ID |
|---|---|---|---|
| Driver A (D1, front axle) | LF (axis1), RF (axis2) | `0x1801E600` (factory default) | `0x1801E001` (factory default) |
| Driver B (D2, rear axle) | LB (axis1), RB (axis2) | `0x1801E610` (reprogrammed) | `0x1801E011` (reprogrammed) |

> Both drivers ship with the **same default IDs**. They must be made
> unique — one at a time, over USB — before sharing one CAN bus.

CAN bus speed: **500 kbps**, 29-bit extended frames.

### Motor-to-side mapping (important — not the obvious split)

The driver split is **front/rear**, not left/right:
- Driver A (D1) = front axle (LF + RF)
- Driver B (D2) = rear axle (LB + RB)

So:
- **Left side** = D1 axis1 (LF) + D2 axis1 (LB) — commanded together
- **Right side** = D1 axis2 (RF) + D2 axis2 (RB) — commanded together

Every left/right command crosses both drivers.

---

## 3. Units — Read This Before Touching Any Constant

This robot uses **geared** hub motors. The driver's CAN protocol natively
speaks **motor-shaft RPM** — that's what the Hall sensors measure, mounted
before the gearbox. Throughout this code, everywhere except the final
CAN-send line, values are in **wheel (gearbox output) RPM** instead.

```
motor_shaft_rpm = wheel_rpm * GEAR_RATIO
wheel_rpm       = motor_shaft_rpm / GEAR_RATIO
```

`GEAR_RATIO = 5`, confirmed with the vendor and cross-checked with a
physical tachometer at the wheel. The gear conversion happens in exactly
one place in the code, right before the CAN send in `loop()`.

---

## 4. Confirmed Calibration Values

| Constant | Value | How it was determined |
|---|---|---|
| `RIGHT_MOTOR_DIR`, `ANGULAR_SIGN`, `LINEAR_SIGN` | -1, -1, -1 | Commanded known simple motions (pure forward, pure turn) and observed actual robot behavior |
| `WHEEL_DIAMETER_M` | 0.254 m (10 inch) | Physically measured |
| `TRACK_WIDTH_M` | 0.635 m | Physically measured |
| `GEAR_RATIO` | 5.0 | Vendor-confirmed + tachometer cross-checked |
| `testAccel` | 100 | Raising this caused Overvoltage faults during fast reversals — see Section 7 |

---

## 5. Configuration Reference (All Tunable Constants)

| Constant | Meaning | Notes |
|---|---|---|
| `MAX_LINEAR_MPS` / `MAX_ANGULAR_RADPS` | Input-level velocity clamp | 2.66 m/s / 8.38 rad/s — matches the theoretical ceiling at `TEST_MAX_WHEEL_RPM`=200 with current wheel/track dimensions |
| `TEST_MAX_WHEEL_RPM` | **Authoritative hardware safety limit** — caps each wheel's final RPM, after kinematics, before gear conversion | See Section 6 |
| `MAX_WHEEL_RPM_STEP_PER_CYCLE` | Software slew-rate limiter (wheel-RPM per send cycle) | Smooths direction changes; does not bypass the driver's own internal ramp lock |
| `COMMS_TIMEOUT_MS` | How long without a status frame before a driver is treated as disconnected | 500ms, well under the driver's own 1.5s CAN watchdog |
| `SEND_INTERVAL_MS` | CAN command send interval | 100ms — must stay under the driver's 1.5s watchdog |
| `PRINT_INTERVAL_MS` | Log print interval | 200ms — independent of send interval |
| `SHOW_RAW_VALUES` | Include raw motor-shaft RPM in the log | `false` by default |
| `RESET_HOLD_MS` | How long the reset command is held/re-asserted | 400ms — did not resolve the known Overvoltage-reset issue, see Section 8 |

---

## 6. Safety Architecture — Why Two Different Limits Exist

1. **`MAX_LINEAR_MPS` / `MAX_ANGULAR_RADPS`** — clamps the *input* before
   kinematics runs. UX/sanity layer, **not** the actual motor protection.
2. **`TEST_MAX_WHEEL_RPM`** — clamps each wheel's *final computed RPM*,
   per wheel, **after** linear and angular combine. This is the
   authoritative hardware safety limit.

Linear and angular add together per wheel, so even conservative per-axis
limits can combine to exceed either one alone. Only the post-kinematics,
per-wheel clamp guarantees the motor never exceeds the intended limit.
**This clamp is intentionally silent** — no warning prints when it
engages.

At `TEST_MAX_WHEEL_RPM=200`, the driver is commanded up to
`200 × GEAR_RATIO(5) = 1000` motor-shaft RPM. Ramp up gradually.

---

## 7. Acceleration / Regenerative Braking — Important Correction

The vendor originally stated acceleration/deceleration is "locked for
gearbox safety." Bench testing showed this was incomplete: raising
`testAccel` to 200–255 caused an **Overvoltage** fault (code 6, *not*
Overcurrent) specifically during fast direction reversals — the
signature of regenerative braking pushing energy back into the bus
faster than it can be absorbed, spiking past `Maxvol` (60V in this
config).

**`testAccel = 100` is the tested-safe value.** The driver's `volBRres`
(brake voltage) parameter, set in the USB programmer software, may be
worth discussing with the vendor if faster safe reversals are needed.

---

## 8. Known Open Issue — Reset Does Not Clear Overvoltage Faults

Sending the documented CAN reset frame (`Data0=0x04`), even held/
re-asserted for `RESET_HOLD_MS` to rule out a timing race, **does not
clear an Overvoltage fault**. Only a full power cycle has been confirmed
to work for that specific fault class.

The protocol document marks the reset bit as `(Optional) — if the user
requires this feature, please specify in advance`, suggesting it may not
be enabled on this driver's firmware by default. **Status: unresolved,
pending vendor confirmation.** Treat a power cycle as the expected
recovery for Overvoltage faults until clarified.

---

## 9. CAN Protocol Reference

**Data0 byte:**

| Value | Meaning |
|---|---|
| `0xC3` | Both axes enabled, speed mode (used by this code) |
| `0xC2` | Axis1 (left) only enabled, speed mode |
| `0xC1` | Axis2 (right) only enabled, speed mode |
| `0x03` / `0x02` / `0x01` | Same enable combinations, torque mode instead |
| `0x04` | Reset (see Section 8 for current limitations) |
| `0x08` | Coast (freewheel, no active hold) |

**Speed command frame** (8 bytes, extended/29-bit ID): Data0 mode/enable
byte, Data1–2 axis2 speed (int16), Data3 axis2 accel, Data4–5 axis1
speed (int16), Data6 axis1 accel, Data7 reserved.

**Status frame** (from driver, 8 bytes): Data0 fault code, Data1
temperature, Data2–3 axis2 speed, Data4–5 axis1 speed, Data6–7 bus
voltage (0.1V units).

**Watchdog:** the driver stops the motor if it doesn't receive a valid
command frame within 1.5 seconds. `SEND_INTERVAL_MS=100` keeps well
within this.

---

## 10. Log Output

One human-readable line prints every `PRINT_INTERVAL_MS`.

**Example (both drivers connected):**
```
t=48213 Lin=0.30 Ang=0.00 TgtL=45 TgtR=45 CmdL=40 CmdR=40 D1F=0 D1T=26 D1LFw=39.0 D1RFw=39.5 D1V=48.2 D2F=0 D2T=27 D2LBw=38.5 D2RBw=39.0 D2V=48.1
```

**Example (D2 physically disconnected):**
```
t=48213 Lin=0.00 Ang=0.00 TgtL=0 TgtR=0 CmdL=0 CmdR=0 D1F=0 D1T=27 D1LFw=0.0 D1RFw=0.0 D1V=48.2 D2=DISCONNECTED
```

**Legend:**

| Label | Meaning |
|---|---|
| `t` | Milliseconds since boot |
| `Lin` | Commanded linear velocity, m/s (as typed) |
| `Ang` | Commanded angular velocity, rad/s (as typed) |
| `TgtL TgtR` | Target wheel RPM (left/right), before the slew ramp |
| `CmdL CmdR` | Actual commanded wheel RPM, after the slew ramp |
| `D1F D1T` | Driver 1 (front) fault code, temperature — **or** `D1=DISCONNECTED` |
| `D1LFm D1RFm` | *(raw only)* Driver 1 raw motor-shaft RPM, LF/RF |
| `D1LFw D1RFw` | Driver 1 wheel RPM (feedback, gear-corrected), LF/RF |
| `D1V` | Driver 1 bus voltage |
| `D2...` | Same fields for Driver 2 (rear), LB/RB |

---

## 11. Safety Features Summary

| Event | Behavior |
|---|---|
| Non-zero driver fault | Immediate stop, one-time alert, bypasses the slew ramp |
| CAN communication lost (no status frame within `COMMS_TIMEOUT_MS`) | Immediate stop, one-time alert, status line shows `DISCONNECTED` |
| Manual reset (`r` over serial) | Sends CAN reset to both drivers, zeroes local setpoints — see Section 8 |

### ⚠️ Known Limitation — No Input-Loss Failsafe

**This variant has no equivalent of the RC failsafe.** The RC version
detects a lost transmitter signal and stops automatically. This serial
version has no timeout on serial input — if you stop typing commands
(or your host application/script disconnects, crashes, or hangs), **the
ESP32 keeps sending the last commanded value indefinitely.** There is
no "no new command received in N seconds" safety stop in this file.

If this code will ever run unattended, or be driven by an external
script/process rather than a human typing into Serial Monitor, adding
an explicit input-timeout stop is strongly recommended before relying
on it — it is not present today.

---

## 12. How to Operate

1. Flash via Arduino IDE (ESP32 board package installed — no `sbus`
   library needed for this variant).
2. Open Serial Monitor at **115200 baud**, line ending set to Newline
   (or Both NL & CR).
3. Type `<linear_m_s> <angular_rad_s>` and press Enter, e.g. `0.3 0.0`
   for straight forward, `0.0 0.5` to turn in place, `0 0` to stop.
4. **With wheels off the ground**, verify:
   - Forward/reverse direction correct
   - Turn direction correct
   - `0 0` actually stops both sides
5. Test comms-loss detection: physically disconnect one driver's CAN
   connection and confirm its block in the log switches to
   `DISCONNECTED` within ~500ms; reconnect and confirm it recovers
   automatically.
6. Only after all of the above check out, proceed to loaded/ground
   testing, starting at a **reduced `TEST_MAX_WHEEL_RPM`** and
   increasing gradually.

### Resetting a faulted driver
Type `r` and press Enter. Sends the documented reset frame to both
drivers and zeroes local setpoints. Check `D1F`/`D2F` = 0 in the next
log line before resuming — see Section 8 for a known limitation with
Overvoltage faults specifically.

---

## 13. Not Yet Implemented

- **Input-loss failsafe** (see the callout in Section 11 — the most
  important gap in this variant)
- Persistent logging (SD card / flash) — log currently only goes to
  Serial Monitor
- ROS / micro-ROS integration
- Odometry publishing
- Resolution of the Overvoltage reset issue (Section 8) — pending vendor
