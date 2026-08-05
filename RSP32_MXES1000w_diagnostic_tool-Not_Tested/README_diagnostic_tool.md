# MXES-1000W Single-Driver CAN Diagnostic Tool

An interactive bring-up and protocol-testing tool for **one** MXES-1000W
driver over CAN — built to exercise every documented command mode, not
just normal driving. This is a hardware/protocol diagnostic tool, **not**
the finalized multi-driver skid-steer stack (see that project's own
README for the actual driving firmware).

---

## 1. Purpose

Use this tool to:
- Verify CAN wiring and communication with a driver before integrating
  it into the full robot
- Exercise every documented `Data0` mode (speed/torque, single/dual
  axis, reset, coast, disable) interactively
- Diagnose driver behavior — fault codes, feedback values, comms
  reliability — in isolation, one driver at a time
- Investigate open questions (e.g. does the CAN reset command actually
  clear a given fault type?) without needing the full robot running

---

## 2. Hardware

- ESP32 DevKit V1
- CAN: GPIO17 (TWAI TX) → level shifter → TJA1050 transceiver → CAN bus
  → **one** MXES-1000W driver
- 120Ω termination at both physical ends of the bus
- Driver CAN IDs: `DRIVER_RX_ID = 0x1801E600`, `DRIVER_TX_ID = 0x1801E001`
  (factory defaults). **If testing the second driver from a reprogrammed
  pair, change these two `#define`s to its actual IDs before flashing.**

---

## 3. Units

Numeric input is sent **directly as the raw CAN protocol setpoint field**
— motor-shaft units, not wheel/gearbox-output units. This is deliberate:
this tool is for testing the driver's actual protocol behavior directly,
without kinematics or gear conversion in the way.

- **In SPEED mode**, the field is motor-shaft RPM.
- **In TORQUE mode**, the same field is current in **Amps**, not RPM.
  Typing `2000` in torque mode requests 2000A — absurd for a 100A-rated
  driver. Use small values (single digits) when testing torque mode.

`wheelRpm` is still shown in the feedback line for reference, derived
via `GEAR_RATIO = 5` (vendor-confirmed, tachometer cross-checked).

---

## 4. Command Menu

Type in Serial Monitor (115200 baud), press Enter after each command.

| Input | Effect | Data0 |
|---|---|---|
| `<number>` | Set the raw setpoint (RPM in speed mode, Amps in torque mode) for whichever axes are currently enabled | — |
| `b` | Both axes enabled, SPEED mode | `0xC3` |
| `1` | Axis1 only enabled, SPEED mode | `0xC2` |
| `2` | Axis2 only enabled, SPEED mode | `0xC1` |
| `t` | Both axes enabled, TORQUE mode | `0x03` |
| `x` | Axis1 only enabled, TORQUE mode | `0x02` |
| `y` | Axis2 only enabled, TORQUE mode | `0x01` |
| `r` | RESET | `0x04` |
| `c` | COAST (freewheel) | `0x08` |
| `d` | DISABLE both axes | `0x00` |
| `h` | Show the command menu again | — |

> **`d` (disable) uses `Data0=0x00`, inferred from the documented bit
> definitions** (bits 0-1 = 00 means both axes disabled). This exact
> value is **not** shown as a standalone example in the manufacturer's
> test-code table — only combinations with axes enabled are. Watch the
> fault code closely the first time you use this to confirm it behaves
> as expected.

Mode changes take effect on the *next* regular send cycle (every 100ms)
— `r` and `c` also send one frame immediately when typed, since those
are one-shot commands rather than an ongoing mode.

---

## 5. Safety Notes — Read Before Using

- **This tool intentionally does NOT hard-clamp your setpoint** the way
  the finalized driving stack does. Its purpose is probing driver
  behavior across the full protocol range. A warning prints if you
  exceed `SUGGESTED_SAFE_TEST_MAX` (300), but the command is **not
  blocked**. You are expected to increase values gradually and watch
  for faults yourself.
- Keep the motor free to spin or securely mounted before testing.
- **Acceleration/regen warning:** raising `testAccel` above 100 has been
  shown (on the main driving stack) to cause Overvoltage faults during
  fast direction reversals — regenerative energy overwhelming the bus.
  Watch for this specifically if you test reversals here.
- **Known open issue:** the CAN reset command (`r`, `Data0=0x04`) did
  **not** clear an Overvoltage fault in testing, even sustained for
  400ms — only a full power cycle did. This may be because the reset
  feature is marked `(Optional)` in the protocol document and might not
  be enabled on this driver's firmware, or Overvoltage may be a
  hardware-latched fault by design. **Status: unresolved, pending the
  vendor.** You can use this tool to help investigate — e.g., trigger a
  CAN Communication Failure (disconnect the CAN wire briefly) and test
  whether `r` clears *that* fault type, to help narrow down whether the
  issue is reset-in-general or specific to Overvoltage.

---

## 6. Communication Loss Detection

If no status frame arrives from the driver within 500ms
(`COMMS_TIMEOUT_MS`), a one-time alert prints:
```
>>> DRIVER CAN COMMUNICATION LOST -- no status frame received <<<
```
and the local setpoint is zeroed. This clears automatically on the next
received frame — no manual action needed for a comms-loss event
specifically.

---

## 7. Example Session

```
MXES-1000W single-driver CAN diagnostic tool ready.
---- COMMAND MENU ----
...
> b
Mode -> SPEED_BOTH (0xC3)
> 200
New setpoint: 200
Mode=SPEED_BOTH  Setpoint=200  Fault=0 (Normal)  Temp=26C  M1_motorRpm=198  M1_wheelRpm=39.6  M2_motorRpm=200  M2_wheelRpm=40.0  Vbus=48.2V
> 1
Mode -> SPEED_AXIS1 (0xC2)
> t
Mode -> TORQUE_BOTH (0x03) -- setpoint is now AMPS, use small values
> 5
CAUTION check skipped (5 is well under threshold)
New setpoint: 5
> r
Sending RESET (0x04) -- see header note on Overvoltage limitation
```

---

## 8. Relationship to the Main Driving Stack

This tool and the finalized multi-driver skid-steer firmware share the
same underlying CAN protocol knowledge (Data0 byte meanings, fault
codes, gear ratio) but serve different purposes:

| | This diagnostic tool | Main driving stack |
|---|---|---|
| Drivers | One | Two (front + rear axle) |
| Input units | Raw motor-shaft RPM/Amps | Wheel RPM / cmd_vel (m/s, rad/s) |
| Setpoint clamp | Soft warning only | Hard-enforced (`TEST_MAX_WHEEL_RPM`) |
| Modes exercised | All documented Data0 values | Speed mode, both axes, only |
| RC input | None (serial only) | SBUS RC + serial fallback |
| Purpose | Protocol/hardware bring-up and investigation | Actual robot operation |

Findings from this tool (e.g. an answer on the reset/Overvoltage
question) should be reflected back into the main stack's README once
confirmed.
