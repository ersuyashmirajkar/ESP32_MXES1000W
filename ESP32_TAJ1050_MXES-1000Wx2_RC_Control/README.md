# ESP32 Skid-Steer RC/CAN Motor Controller

Firmware for a 4-wheel skid-steer robot, driven by two MXES-1000W dual-axis
BLDC motor drivers over CAN, controlled by SBUS RC (with a serial `cmd_vel`
fallback for bench testing).

---

## 1. What This Does

Reads an SBUS RC receiver (linear stick, angular stick, speed-multiplier
scroll wheel), converts that into a skid-steer `cmd_vel` (linear m/s,
angular rad/s), runs standard differential-drive kinematics to get a target
**wheel RPM** for each side, ramps toward that target smoothly, converts to
motor-shaft RPM via the gearbox ratio, and sends CAN speed commands to two
MXES-1000W drivers (4 motors total — front axle + rear axle).

A serial `cmd_vel` fallback (`<linear_m_s> <angular_rad_s>`) is available
for bench testing without a transmitter connected.

---

## 2. Hardware

### Components
- ESP32 DevKit V1
- SBUS RC receiver
- 2× MXES-1000W dual-axis BLDC driver (CAN control)
- 4× geared hub motor (Hall sensor feedback, on the motor shaft, before
  the gearbox)
- CAN transceiver: TJA1050 (5V part)
- Bidirectional logic level shifter (3.3V ↔ 5V), for the CAN TX/RX lines
  between the ESP32 and the TJA1050
- 120Ω termination resistors ×2 (one at each physical end of the CAN bus)

### Wiring

**ESP32 ↔ SBUS receiver:**
| ESP32 | SBUS RX |
|---|---|
| GPIO15 | RX (inverted UART, standard SBUS) |

**ESP32 ↔ CAN chain:**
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
> unique — one at a time, over USB — before sharing one CAN bus, or the
> ESP32 cannot tell them apart.

CAN bus speed: **500 kbps**, 29-bit extended frames.

### Motor-to-side mapping (important — not the obvious split)

The driver split is **front/rear**, not left/right:
- Driver A (D1) = front axle (LF + RF)
- Driver B (D2) = rear axle (LB + RB)

So:
- **Left side** = D1 axis1 (LF) + D2 axis1 (LB) — commanded together
- **Right side** = D1 axis2 (RF) + D2 axis2 (RB) — commanded together

Every left/right command crosses both drivers. This was confirmed against
actual wiring before writing the kinematics code — don't assume "driver A
= left" without re-checking your own wiring if you build a second unit.

---

## 3. Units — Read This Before Touching Any Constant

This robot uses **geared** hub motors. The driver's CAN protocol natively
speaks **motor-shaft RPM** — that's what the Hall sensors measure, mounted
before the gearbox. Throughout this code, everywhere except the final
CAN-send line, values are in **wheel (gearbox output) RPM** instead,
because that's the real-world speed that matters.

```
motor_shaft_rpm = wheel_rpm * GEAR_RATIO
wheel_rpm       = motor_shaft_rpm / GEAR_RATIO
```

`GEAR_RATIO = 5`, confirmed with the vendor and cross-checked with a
physical tachometer at the wheel.

The gear conversion happens in **exactly one place** in the code — right
before the CAN send in `loop()` — making it easy to audit.

---

## 4. Confirmed Calibration Values

These were measured or empirically validated on the bench — don't
re-guess them without re-testing the same way if hardware changes.

| Constant | Value | How it was determined |
|---|---|---|
| `CH_ANGULAR` / `CH_LINEAR` / `CH_SPEED_MULTIPLIER` | 0 / 1 / 7 | Watched raw channel prints while moving each RC control individually |
| RC raw range | 200 (min) .. 1000 (center) .. 1800 (max) | Read from SBUS data directly |
| `RIGHT_MOTOR_DIR`, `ANGULAR_SIGN`, `LINEAR_SIGN` | -1, -1, -1 | Commanded known simple motions (pure forward, pure turn) and observed actual robot behavior |
| `WHEEL_DIAMETER_M` | 0.254 m (10 inch) | Physically measured |
| `TRACK_WIDTH_M` | 0.635 m | Physically measured |
| `GEAR_RATIO` | 5.0 | Vendor-confirmed + tachometer cross-checked |
| `testAccel` | 100 | See Section 7 — raising this caused Overvoltage faults during fast reversals |

---

## 5. Configuration Reference (All Tunable Constants)

| Constant | Meaning | Notes |
|---|---|---|
| `RC_DEADBAND` | Ignores stick/mechanical noise around center (±100 by default) | Widen if idle stick jitters outside this range |
| `MIN_SPEED_MULTIPLIER` | Speed multiplier at scroll-wheel minimum (0.2 = 20%) | Not zero — scroll-min still allows slow controlled movement |
| `INVERT_SPEED_MULTIPLIER` | Flip scroll-wheel direction if "max" reads as RC_MIN | Diagnosed via debug printing; currently `false` |
| `MAX_LINEAR_MPS` / `MAX_ANGULAR_RADPS` | Input-level velocity clamp | 2.66 m/s / 8.38 rad/s — matches the theoretical ceiling at `TEST_MAX_WHEEL_RPM`=200 with current wheel/track dimensions |
| `TEST_MAX_WHEEL_RPM` | **Authoritative hardware safety limit** — caps each wheel's final RPM, after kinematics, before gear conversion | See Section 6 for why this is the "real" limit, not the linear/angular clamp |
| `MAX_WHEEL_RPM_STEP_PER_CYCLE` | Software slew-rate limiter (wheel-RPM per send cycle) | Smooths direction changes; does not bypass the driver's own internal ramp lock |
| `COMMS_TIMEOUT_MS` | How long without a status frame before a driver is treated as disconnected | 500ms, well under the driver's own 1.5s CAN watchdog |
| `SEND_INTERVAL_MS` | CAN command send interval | 100ms — must stay under the driver's 1.5s watchdog |
| `PRINT_INTERVAL_MS` | Log print interval | 200ms — independent of send interval, change freely |
| `SHOW_RAW_VALUES` | Include raw RC ticks + raw motor-shaft RPM in the log | `false` by default — shows only converted/meaningful values |
| `RESET_HOLD_MS` | How long the reset command is held/re-asserted | 400ms — see Section 8, this did not resolve the known Overvoltage-reset issue |

---

## 6. Safety Architecture — Why Two Different Limits Exist

The code has two layers that look similar but serve different purposes:

1. **`MAX_LINEAR_MPS` / `MAX_ANGULAR_RADPS`** — clamps the *input* before
   kinematics runs. This is a UX/sanity layer (keeps cmd_vel in meaningful
   units, shapes stick response), **not** the actual motor protection.
2. **`TEST_MAX_WHEEL_RPM`** — clamps each wheel's *final computed RPM*,
   per wheel, **after** linear and angular combine. This is the
   authoritative hardware safety limit.

Why both are needed: linear and angular add together per wheel
(`leftWheel = linear − angular×trackwidth/2`). Even conservative
per-axis limits can combine (forward + hard turn simultaneously) to
exceed either one alone. Only a clamp applied *after* kinematics, per
wheel, guarantees the motor never sees more than the intended limit
regardless of how inputs combine. **This clamp is intentionally silent**
— no warning prints when it engages.

At `TEST_MAX_WHEEL_RPM=200`, the driver is commanded up to
`200 × GEAR_RATIO(5) = 1000` motor-shaft RPM. Ramp up to this value
gradually across multiple tests after any change to gear ratio, wheel
size, or track width — don't jump straight to it.

---

## 7. Acceleration / Regenerative Braking — Important Correction

The vendor originally stated acceleration/deceleration is "locked for
gearbox safety." Bench testing showed this was an incomplete picture:
raising `testAccel` to 200–255 caused an **Overvoltage** fault (fault
code 6, *not* Overcurrent) specifically during fast direction reversals.

This is the signature of **regenerative braking**: a fast reversal
briefly turns the motor into a generator, pushing energy back into the
bus faster than it can be absorbed, spiking voltage past `Maxvol` (60V
in this configuration).

**`testAccel = 100` is the tested-safe value.** Do not raise it without
re-validating carefully (wheels off the ground, watching specifically
for Overvoltage during reversals). The driver's `volBRres` (brake
voltage) parameter, set in the USB programmer software, may be worth
discussing with the vendor if faster safe reversals are ever needed —
it isn't exposed over this CAN protocol.

---

## 8. Known Open Issue — Reset Does Not Clear Overvoltage Faults

Sending the documented CAN reset frame (`Data0=0x04`) — even held/
re-asserted for 400ms to rule out a timing race — **does not clear an
Overvoltage fault**. Only a full power cycle does.

The protocol document marks the reset bit as `(Optional) — if the user
requires this feature, please specify in advance`, which suggests it may
not be enabled on this driver's firmware by default, or Overvoltage
specifically may be a hardware-latched fault by design (a deliberate
safety measure against software-resetting past a real electrical event).

**Status: unresolved, pending a direct answer from the vendor.** The
reset function (`r` over serial) works as a mechanism — it sends the
correct documented frame — but its effectiveness for this specific fault
class has not been confirmed. Treat a power cycle as the expected
recovery procedure for Overvoltage faults until this is clarified.

Safer, lower-risk ways to test the reset mechanism on other fault types
(without repeatedly stressing the bus electrically):
- Trigger a CAN Communication Failure (fault 29) by pausing CAN sends for
  >1.5s, then test reset — zero electrical risk.
- Temporarily raise `Minvol` above the actual bus voltage in the USB
  software to force an Undervoltage fault with no real electrical event,
  then test reset, then restore `Minvol`.

---

## 9. CAN Protocol Reference

**Data0 byte** (Data0 controls enable/disable, mode, reset, coast for
both axes in one byte):

| Value | Meaning |
|---|---|
| `0xC3` | Both axes enabled, speed mode (used by this code) |
| `0xC2` | Axis1 (left) only enabled, speed mode |
| `0xC1` | Axis2 (right) only enabled, speed mode |
| `0x03` / `0x02` / `0x01` | Same enable combinations, but torque mode instead of speed |
| `0x04` | Reset (clears a fault — see Section 8 for current limitations) |
| `0x08` | Coast (freewheel, no active hold) |

**Speed command frame** (8 bytes, extended/29-bit ID):
- Data0: mode/enable byte (see above)
- Data1–2: axis2 speed (int16, high byte then low byte)
- Data3: axis2 accel/decel
- Data4–5: axis1 speed (int16, high byte then low byte)
- Data6: axis1 accel/decel
- Data7: reserved (0x04 default)

**Status frame** (from driver, 8 bytes):
- Data0: fault code
- Data1: temperature (°C)
- Data2–3: axis2 speed (motor-shaft RPM)
- Data4–5: axis1 speed (motor-shaft RPM)
- Data6–7: bus voltage (0.1V units)

**Watchdog:** the driver stops the motor if it doesn't receive a valid
command frame within 1.5 seconds. `SEND_INTERVAL_MS=100` keeps well
within this.

---

## 10. Log Output

One human-readable line prints every `PRINT_INTERVAL_MS`, independent of
the CAN send rate. Every value has a short label — no separate header
line needed to read it.

**Example (both drivers connected):**
```
t=48213 Mult=1.00 Lin=2.66 Ang=0.00 TgtL=200 TgtR=200 CmdL=192 CmdR=192 D1F=0 D1T=26 D1LFw=190.4 D1RFw=191.0 D1V=48.2 D2F=0 D2T=27 D2LBw=188.9 D2RBw=189.5 D2V=48.1
```

**Example (D2 physically disconnected):**
```
t=48213 Mult=1.00 Lin=0.00 Ang=0.00 TgtL=0 TgtR=0 CmdL=0 CmdR=0 D1F=0 D1T=27 D1LFw=0.0 D1RFw=0.0 D1V=48.2 D2=DISCONNECTED
```

**Legend:**

| Label | Meaning |
|---|---|
| `t` | Milliseconds since boot |
| `rL rA rM` | *(raw only)* Raw RC channel ticks: linear, angular, multiplier |
| `Mult` | Computed speed multiplier (0.2–1.0) |
| `Lin` | Commanded linear velocity, m/s |
| `Ang` | Commanded angular velocity, rad/s |
| `TgtL TgtR` | Target wheel RPM (left/right), before the slew ramp |
| `CmdL CmdR` | Actual commanded wheel RPM, after the slew ramp — what's really being sent |
| `D1F D1T` | Driver 1 (front) fault code, temperature — **or** `D1=DISCONNECTED` if no frame received within `COMMS_TIMEOUT_MS` |
| `D1LFm D1RFm` | *(raw only)* Driver 1 raw motor-shaft RPM, LF/RF |
| `D1LFw D1RFw` | Driver 1 wheel RPM (feedback, gear-corrected), LF/RF |
| `D1V` | Driver 1 bus voltage |
| `D2...` | Same fields for Driver 2 (rear), LB/RB |

---

## 11. Safety Features Summary

| Event | Behavior |
|---|---|
| RC failsafe (lost transmitter signal) | Immediate stop, bypasses the slew ramp entirely |
| Non-zero driver fault | Immediate stop, one-time alert printed, bypasses the slew ramp |
| CAN communication lost (no status frame within `COMMS_TIMEOUT_MS`) | Immediate stop, one-time alert, status line shows `DISCONNECTED` until a fresh frame arrives |
| Manual reset (`r` over serial) | Sends CAN reset to both drivers, zeroes local setpoints — see Section 8 for a known limitation |

---

## 12. How to Operate

1. Flash via Arduino IDE (ESP32 board package + `sbus` library installed).
2. Open Serial Monitor at **115200 baud**.
3. Power the RC transmitter and receiver; confirm the log line updates as
   you move the sticks and scroll wheel.
4. **With wheels off the ground**, verify:
   - Forward/reverse direction correct
   - Turn direction correct
   - Scroll wheel scales speed as expected
   - Centering sticks returns `Lin`/`Ang` to 0 (deadband working)
5. Test RC failsafe: power off the transmitter (not just center sticks)
   and confirm `>>> RC FAILSAFE -- STOPPING <<<` prints and `CmdL`/`CmdR`
   return to 0.
6. Test comms-loss detection: physically disconnect one driver's CAN
   connection and confirm its block in the log switches to
   `DISCONNECTED` within ~500ms; reconnect and confirm it recovers
   automatically.
7. Only after all of the above check out, proceed to loaded/ground
   testing, starting at a **reduced `TEST_MAX_WHEEL_RPM`** and
   increasing gradually.

### Resetting a faulted driver
Type `r` and press Enter in Serial Monitor. This sends the documented
reset frame to both drivers and zeroes local setpoints. **A reset does
not fix the underlying cause of the fault** — check the fault code has
actually cleared (`D1F`/`D2F` = 0) before resuming. See Section 8 for a
known limitation with Overvoltage faults specifically.

### Serial cmd_vel fallback
For bench testing without a transmitter, type `<linear_m_s> <angular_rad_s>`
and press Enter, e.g. `0.3 0.0` for straight, `0.0 0.5` to turn in place.

---

## 13. Not Yet Implemented

- Persistent logging (SD card / flash) — log currently only goes to
  Serial Monitor and is lost when the session closes
- ROS / micro-ROS integration — this is a standalone bench-test stack
  with a serial `cmd_vel` fallback, not yet connected to a ROS node
- Odometry publishing
- Resolution of the Overvoltage reset issue (Section 8) — pending vendor
