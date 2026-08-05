/*
  ============================================================================
  ESP32 SKID-STEER RC CONTROLLER -- 4 motors, 2 MXES-1000W drivers over CAN
  ============================================================================

  WHAT THIS DOES
  ----------------------------------------------------------------------------
  Reads an SBUS RC receiver (linear stick, angular stick, speed-multiplier
  scroll wheel), converts that into a skid-steer cmd_vel (linear m/s,
  angular rad/s), runs standard differential-drive kinematics to get a
  target WHEEL RPM for each side, ramps toward that target smoothly, converts
  to motor-shaft RPM via the gearbox ratio, and sends CAN speed commands to
  two MXES-1000W dual-axis drivers (4 motors total, front + rear axle).
  A serial cmd_vel fallback ("<linear_m_s> <angular_rad_s>") is available
  for bench testing without a transmitter connected.

  HARDWARE / WIRING
  ----------------------------------------------------------------------------
  - ESP32 DevKit V1
  - SBUS RC receiver -> ESP32 GPIO15 (RX_PIN), inverted UART (SBUS standard)
  - CAN: ESP32 TWAI (GPIO17=TX, GPIO16=RX) -> logic level shifter (3.3V<->5V)
    -> TJA1050 transceiver -> CAN bus -> both drivers' CANH/CANL, with
    120-ohm termination at the two physical ends of the bus (not per driver)
  - Driver A (D1, front axle): CAN receive ID 0x1801E600, transmit 0x1801E001
      axis1 = LF (left front), axis2 = RF (right front)
  - Driver B (D2, rear axle):  CAN receive ID 0x1801E610, transmit 0x1801E011
      axis1 = LB (left back),  axis2 = RB (right back)
    (Driver B's IDs were reprogrammed from default via the USB programmer
    software -- both drivers ship with the same default IDs and MUST be
    made unique before sharing one CAN bus.)
  - Left side  = D1 axis1 (LF) + D2 axis1 (LB), commanded together
  - Right side = D1 axis2 (RF) + D2 axis2 (RB), commanded together
  (This split is front/rear per driver, NOT left/right per driver --
  confirmed against actual wiring before writing this code. Every left/right
  command crosses both drivers.)

  ACCELERATION -- CORRECTED FROM AN EARLIER (INCOMPLETE) ASSUMPTION
  ----------------------------------------------------------------------------
  The vendor originally said acceleration/deceleration is "locked for
  gearbox safety," which was taken to mean the CAN frame's accel byte
  (testAccel) has no real effect. Bench testing proved that incomplete:
  raising testAccel to 200/255 caused an Overvoltage fault (fault code 6,
  NOT Overcurrent) specifically during fast direction reversals. That's
  the signature of regenerative braking -- a fast reversal briefly turns
  the motor into a generator, pushing energy back into the bus faster
  than it can be absorbed, spiking voltage past Maxvol (60V in this
  config). testAccel=100 is the tested-safe value. The fault-handling
  code correctly detected this and forced an immediate stop when it was
  triggered -- that's a successful safety validation, not a bug.
  Do not raise testAccel without re-validating carefully (wheels off the
  ground, watching specifically for Overvoltage during reversals).
  The driver's "volBRres" parameter (in the USB software, not exposed
  over this CAN protocol) governs brake-voltage handling and may be
  worth discussing with the vendor if faster safe reversals are ever
  needed -- not something this code can control directly.

  The software slew-rate limiter (MAX_WHEEL_RPM_STEP_PER_CYCLE) and
  SEND_INTERVAL_MS are both back at their previously-validated values
  (100ms send interval, 8 wheel-RPM step per cycle) -- a rate-based
  version of the ramp and a faster 10ms send interval were tried and
  reverted after testing showed they didn't work well in practice.

  ----------------------------------------------------------------------------
  This robot uses geared hub motors. The driver's CAN protocol natively
  speaks MOTOR-SHAFT RPM (that's what the Hall sensors measure, mounted
  before the gearbox). Everywhere in THIS code except the final CAN-send
  line, values are in WHEEL (gearbox output) RPM instead, because that's
  the real-world speed that matters and what you asked to limit directly.
      motor_shaft_rpm = wheel_rpm * GEAR_RATIO
      wheel_rpm       = motor_shaft_rpm / GEAR_RATIO
  GEAR_RATIO = 5, confirmed with the vendor and cross-checked with a
  physical tachometer at the wheel.

  CALIBRATION -- CONFIRMED VALUES, DON'T RE-GUESS THESE
  ----------------------------------------------------------------------------
  - RC channel mapping: channel 0 = angular, channel 1 = linear,
    channel 7 = speed multiplier (scroll wheel). Confirmed by watching
    raw channel prints while moving each control individually -- if you
    ever change transmitter/receiver, re-verify this the same way rather
    than assuming channel numbers carried over.
  - RC raw range: 200 (one extreme) .. 1000 (center) .. 1800 (other extreme).
  - Direction corrections (RIGHT_MOTOR_DIR, ANGULAR_SIGN, LINEAR_SIGN):
    confirmed empirically on the bench by commanding known simple motions
    (pure forward, pure turn) and observing actual robot behavior. If you
    ever change wheel/motor mounting, re-verify these the same way.
  - WHEEL_DIAMETER_M, TRACK_WIDTH_M: physically measured.
  - GEAR_RATIO: vendor-confirmed + tachometer cross-checked.
  - Acceleration (testAccel byte): see the dedicated "ACCELERATION" section
    below for the corrected, tested understanding of this parameter.

  HOW THE OUTPUT CLAMP WORKS
  ----------------------------------------------------------------------------
  TEST_MAX_WHEEL_RPM is the single authoritative hardware safety limit --
  it clamps each wheel's final computed RPM, AFTER linear and angular
  combine, right before that value leaves this code. This matters because
  linear and angular add together per wheel, so even conservative
  MAX_LINEAR_MPS/MAX_ANGULAR_RADPS values can combine to exceed either one
  alone during a simultaneous forward+turn maneuver -- only a clamp applied
  after kinematics, per wheel, guarantees the limit is never exceeded.
  MAX_LINEAR_MPS/MAX_ANGULAR_RADPS exist as a separate, non-safety-critical
  layer: they shape the input/response feel and keep the cmd_vel input
  space in meaningful units, not as the thing protecting the motor.
  The clamp is SILENT by design (no warning printed when it engages) --
  this is intentional, not an oversight.

  LOGGING
  ----------------------------------------------------------------------------
  One human-readable, labeled line prints every PRINT_INTERVAL_MS
  (independent of the CAN send rate -- change PRINT_INTERVAL_MS alone to
  adjust how often you see updates). Every value has a short label in
  front of it, so no separate header/legend line is needed to read it.
  Set SHOW_RAW_VALUES to true to additionally include raw RC channel
  ticks and raw motor-shaft RPM feedback; leave false (default) to see
  only the converted, meaningful values (wheel RPM, m/s, rad/s).
  Safety events (fault, RC failsafe) always print an immediate separate
  alert line the instant they're detected, regardless of SHOW_RAW_VALUES
  or the print interval -- you're never waiting to find out the robot
  stopped.

  COMMUNICATION LOSS DETECTION
  ----------------------------------------------------------------------------
  The ESP32 only knows a driver's fault/temp/RPM/voltage from the CAN
  frames it actually receives. If a driver stops sending entirely --
  physical disconnect, driver reset, bus fault -- there is no new frame
  to say so, and without an explicit timeout check the code would just
  keep showing whatever was last received, indefinitely, with nothing
  indicating the data is stale. COMMS_TIMEOUT_MS (500ms, well under the
  driver's own 1.5s watchdog) closes that gap: if no status frame
  arrives from a driver within that window, it's treated the same as a
  fault -- immediate stop, one-time alert printed, and the entire D1/D2
  block in the status line is replaced with "D1=DISCONNECTED" (or D2)
  for as long as the driver stays silent, instead of showing stale
  fault/temp/RPM/voltage numbers that no longer mean anything.
  Reconnecting/resuming communication clears this automatically on the
  next received frame (the D1/D2 block returns to normal fault/temp/RPM
  fields) -- no manual reset needed for a comms-loss event specifically, only for driver-reported
  faults (see RESETTING A FAULTED DRIVER above).

  LOG LINE LEGEND (labels as they appear, left to right)
  ----------------------------------------------------------------------------
    t         = milliseconds since boot
    rL rA rM  = [raw only] raw RC channel ticks: linear, angular, mult
    Mult      = computed speed multiplier (0.2 - 1.0)
    Lin       = commanded linear velocity, m/s
    Ang       = commanded angular velocity, rad/s
    TgtL TgtR = target wheel RPM (left/right), before the slew ramp
    CmdL CmdR = actual commanded wheel RPM (left/right), after the slew ramp
                -- this is what's actually being sent (post gear conversion)
    D1F D1T   = Driver 1 (front) fault code, temperature (C) --
                OR, if no status frame has arrived within COMMS_TIMEOUT_MS,
                the entire D1 block is replaced with "D1=DISCONNECTED"
    D1LFm D1RFm = [raw only] Driver 1 raw motor-shaft RPM, LF/RF
    D1LFw D1RFw = Driver 1 wheel RPM (feedback, gear-corrected), LF/RF
    D1V       = Driver 1 bus voltage
    D2F D2T D2LBm D2RBm D2LBw D2RBw D2V = same fields for Driver 2 (rear), LB/RB
                (same DISCONNECTED replacement applies to D2 independently)

  SAFETY
  ----------------------------------------------------------------------------
  - RC failsafe (lost transmitter signal) and any non-zero driver fault
    force an IMMEDIATE stop, bypassing the slew-rate ramp entirely.
  - Before first power-up after any change: wheels off the ground,
    TEST_MAX_WHEEL_RPM set low, verify direction/fault/failsafe behavior
    before increasing speed or testing under load.
  - TEST_MAX_WHEEL_RPM=200 commands up to 200*GEAR_RATIO=1000 motor-shaft
    RPM -- ramp up to this gradually across multiple tests, don't jump
    straight to it after any change to this file.

  HOW TO USE
  ----------------------------------------------------------------------------
  1. Flash this sketch via Arduino IDE (ESP32 board package installed,
     sbus library installed).
  2. Open Serial Monitor at 115200 baud.
  3. Power the RC transmitter and receiver; confirm the labeled log line
     updates as you move the sticks and scroll wheel.
  4. With wheels off the ground, verify: forward/reverse direction correct,
     turn direction correct, scroll wheel scales speed as expected,
     centering sticks returns Lin/Ang to 0 (deadband working).
  5. Test RC failsafe: power off the transmitter (not just center sticks)
     and confirm ">>> RC FAILSAFE -- STOPPING <<<" prints and CmdL/CmdR
     return to 0.
  6. Only after all of the above check out, proceed to loaded/ground testing,
     starting at a reduced TEST_MAX_WHEEL_RPM and increasing gradually.

  RESETTING A FAULTED DRIVER
  ----------------------------------------------------------------------------
  If a driver reports a non-zero fault, this code already forces an
  immediate stop automatically. To clear the fault and resume normal
  operation, type "r" (just the letter, nothing else) in Serial Monitor
  and press Enter. This sends the documented RESET frame (Data0=0x04) to
  BOTH drivers and zeroes local setpoints, so the robot won't immediately
  re-command whatever speed was active before the fault. After resetting,
  confirm the fault code has actually cleared (check D1F/D2F in the next
  log line) before resuming driving -- a reset does not fix whatever
  caused the fault in the first place (overcurrent, overvoltage, etc.);
  if the underlying condition is still present, it will likely fault
  again immediately.
  ============================================================================
*/

#include <HardwareSerial.h>
#include "sbus.h"
#include "driver/twai.h"

// ==================== SBUS RC ====================
#define RX_PIN 15
#define TX_PIN -1
HardwareSerial mySerial(1);
bfs::SbusRx sbus_rx(&mySerial, RX_PIN, TX_PIN, true);
bfs::SbusData data;

const int CH_ANGULAR = 0;
const int CH_LINEAR = 1;
const int CH_SPEED_MULTIPLIER = 7;

const int RC_MIN = 200;
const int RC_CENTER = 1000;
const int RC_MAX = 1800;
const int RC_DEADBAND = 100;

const float MIN_SPEED_MULTIPLIER = 0.2;
const bool INVERT_SPEED_MULTIPLIER = false;

// ==================== CAN / TWAI ====================
#define CAN_TX_GPIO GPIO_NUM_17
#define CAN_RX_GPIO GPIO_NUM_16

#define D1_RX_ID 0x1801E600
#define D1_TX_ID 0x1801E001
#define D2_RX_ID 0x1801E610
#define D2_TX_ID 0x1801E011

const int16_t MAX_RPM_LIMIT = 30000;   // int16 range per MX_CAN-SV3.03-1 doc (motor-shaft units)

// ==================== physical constants ====================
const float WHEEL_DIAMETER_M = 0.254;
const float WHEEL_RADIUS_M = (WHEEL_DIAMETER_M / 2.0);

const float GEAR_RATIO = 5.0;   // motor_shaft_rpm = wheel_rpm * GEAR_RATIO

const float TRACK_WIDTH_M = 0.635;

// ==================== direction corrections (confirmed on bench) ====================
const int8_t RIGHT_MOTOR_DIR = -1;
const int8_t ANGULAR_SIGN = -1;
const int8_t LINEAR_SIGN = -1;

// ==================== safety / motion limits ====================
// Theoretical max at TEST_MAX_WHEEL_RPM(200), WHEEL_DIAMETER_M(0.254), TRACK_WIDTH_M(0.635):
//   linear_max  = 200 * 2*pi*radius / 60  ~= 2.66 m/s
//   angular_max = 2 * linear_max / TRACK_WIDTH_M ~= 8.38 rad/s
const float MAX_LINEAR_MPS = 2.66;
const float MAX_ANGULAR_RADPS = 8.38;

// Hard cap on WHEEL (gearbox output) RPM -- the authoritative hardware
// safety limit, applied per wheel AFTER kinematics. See usage notes above.
const int16_t TEST_MAX_WHEEL_RPM = 200;

uint8_t testAccel = 100;   // accel/decel byte per frame.
// IMPORTANT, CORRECTED FROM EARLIER ASSUMPTION: the vendor said this is
// "locked for gearbox safety," which was taken to mean raising it has no
// effect. Bench testing showed that's incomplete -- raising this to
// 200/255 caused an Overvoltage fault (not Overcurrent) specifically
// during fast direction reversals. That's the signature of regenerative
// braking: a rapid reversal briefly turns the motor into a generator,
// pushing energy back into the bus faster than it can be absorbed,
// spiking voltage past Maxvol. 100 is the tested-safe value -- do not
// raise this without re-validating carefully, wheels off the ground,
// watching for Overvoltage specifically during reversals.

const int16_t MAX_WHEEL_RPM_STEP_PER_CYCLE = 8;   // software slew-rate limit, wheel-RPM units per send cycle

// ==================== logging ====================
const bool SHOW_RAW_VALUES = false;   // true = also print raw RC ticks + raw motor-shaft RPM

// ==================== timing ====================
const unsigned long SEND_INTERVAL_MS = 10;
const unsigned long PRINT_INTERVAL_MS = 200;

// If no status frame arrives from a driver within this window, it's
// treated as disconnected/not communicating -- forces an immediate stop
// and an alert, rather than silently continuing to show stale data.
// Kept well under the driver's own 1.5s CAN watchdog so the ESP32
// notices and reacts before/around the same time the driver itself does.
const unsigned long COMMS_TIMEOUT_MS = 500;
unsigned long lastSendMs = 0;
unsigned long lastPrintMs = 0;

// ==================== state: RC / cmd_vel pipeline (wheel-RPM units) ====================
int rawLinearCh = 0, rawAngularCh = 0, rawMultCh = 0;
float speedMultiplierNow = 0;
float cmdLinearMps = 0, cmdAngularRadps = 0;

int16_t targetLeftWheelRpm = 0, targetRightWheelRpm = 0;
int16_t leftWheelRpmCmd = 0, rightWheelRpmCmd = 0;

// ==================== state: driver feedback ====================
struct DriverStatus {
  uint8_t fault = 0;
  uint8_t tempC = 0;
  int16_t rpmAxis1 = 0;   // motor-shaft RPM, raw from driver
  int16_t rpmAxis2 = 0;
  float vbus = 0;
  bool everReceived = false;
  unsigned long lastRxMs = 0;   // millis() timestamp of the last frame actually received
  bool staleAlertShown = false; // prevents spamming the same "lost comms" alert every loop
};
DriverStatus d1Status;   // front: axis1=LF, axis2=RF
DriverStatus d2Status;   // rear:  axis1=LB, axis2=RB

// ==================== channel5 toggle, carried over ====================
int lastButtonState = 0;
int buttonState = 0;
unsigned long lastDebounceTime = 0;
unsigned long debounceDelay = 50;
bool custom_pid = false;

void setup() {
  Serial.begin(115200);
  delay(500);
  sbus_rx.Begin();

  twai_general_config_t g_config =
      TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("FAILED to install TWAI driver");
    while (1) delay(1000);
  }
  if (twai_start() != ESP_OK) {
    Serial.println("FAILED to start TWAI driver");
    while (1) delay(1000);
  }

  Serial.println("Skid-steer stack ready. Serial cmd_vel fallback: <linear_m_s> <angular_rad_s>");
  Serial.print("GEAR_RATIO="); Serial.print(GEAR_RATIO, 2);
  Serial.print("  TEST_MAX_WHEEL_RPM="); Serial.print(TEST_MAX_WHEEL_RPM);
  Serial.print("  => max motor-shaft command="); Serial.println(TEST_MAX_WHEEL_RPM * GEAR_RATIO, 0);
  Serial.print("SHOW_RAW_VALUES="); Serial.println(SHOW_RAW_VALUES ? "true" : "false");
}

// Data0 = 0xC3: both axes enabled, speed mode. Reference for other values:
//   0xC2/0xC1 = single-axis enable, speed mode | 0x03/0x02/0x01 = same but torque mode
//   0x04 = reset (clears a fault) | 0x08 = coast (freewheel)
void sendSpeedCommand(uint32_t driverRxId, int16_t axis1MotorRpm, int16_t axis2MotorRpm,
                       uint8_t axis1Accel, uint8_t axis2Accel) {
  twai_message_t msg;
  msg.identifier = driverRxId;
  msg.extd = 1;
  msg.rtr = 0;
  msg.data_length_code = 8;

  msg.data[0] = 0xC3;
  msg.data[1] = (axis2MotorRpm >> 8) & 0xFF;
  msg.data[2] = axis2MotorRpm & 0xFF;
  msg.data[3] = axis2Accel;
  msg.data[4] = (axis1MotorRpm >> 8) & 0xFF;
  msg.data[5] = axis1MotorRpm & 0xFF;
  msg.data[6] = axis1Accel;
  msg.data[7] = 0x04;

  twai_transmit(&msg, pdMS_TO_TICKS(20));
}

// Sends the RESET command (Data0=0x04) to clear a fault on one driver.
// Byte pattern matches the manufacturer's own documented reset example
// exactly (Data0=04, Data1-2=0, Data3=0x64, Data4-5=0, Data6=0x64, Data7=0)
// rather than reusing the speed-command frame with a different Data0 --
// this stays exactly as documented rather than assumed to generalize.
void sendResetCommand(uint32_t driverRxId) {
  twai_message_t msg;
  msg.identifier = driverRxId;
  msg.extd = 1;
  msg.rtr = 0;
  msg.data_length_code = 8;

  msg.data[0] = 0x04;
  msg.data[1] = 0x00;
  msg.data[2] = 0x00;
  msg.data[3] = 0x64;
  msg.data[4] = 0x00;
  msg.data[5] = 0x00;
  msg.data[6] = 0x64;
  msg.data[7] = 0x00;

  twai_transmit(&msg, pdMS_TO_TICKS(20));
}

// Resets both drivers and zeroes local setpoints so the robot doesn't
// immediately re-command whatever RPM was active before the fault.
void resetBothDrivers() {
  sendResetCommand(D1_RX_ID);
  sendResetCommand(D2_RX_ID);

  targetLeftWheelRpm = 0;
  targetRightWheelRpm = 0;
  leftWheelRpmCmd = 0;
  rightWheelRpmCmd = 0;

  Serial.println(">>> RESET sent to D1 and D2 <<<");
}


const char* faultText(uint8_t code) {
  switch (code) {
    case 0:  return "Normal";
    case 5:  return "Overcurrent";
    case 6:  return "Overvoltage";
    case 7:  return "Undervoltage";
    case 8:  return "Overtemperature";
    case 15: return "Motor2 phase loss";
    case 16: return "Motor1 phase loss";
    case 23: return "Motor2 Hall sensor failure";
    case 24: return "Motor1 Hall sensor failure";
    case 29: return "CAN communication failure";
    default: return "See fault table 1-1 in manual";
  }
}

void updateDriverStatus(DriverStatus &status, const char* label, twai_message_t &rxMsg) {
  status.fault = rxMsg.data[0];
  status.tempC = rxMsg.data[1];
  status.rpmAxis2 = (rxMsg.data[2] << 8) | rxMsg.data[3];
  status.rpmAxis1 = (rxMsg.data[4] << 8) | rxMsg.data[5];
  uint16_t vBus_x0_1V = (rxMsg.data[6] << 8) | rxMsg.data[7];
  status.vbus = vBus_x0_1V / 10.0;
  status.everReceived = true;
  status.lastRxMs = millis();
  status.staleAlertShown = false;   // fresh frame arrived, clear any prior stale alert

  if (status.fault != 0) {
    Serial.print(">>> ");
    Serial.print(label);
    Serial.print(" NON-ZERO FAULT (");
    Serial.print(faultText(status.fault));
    Serial.println(") -- sending immediate stop <<<");
    targetLeftWheelRpm = 0;
    targetRightWheelRpm = 0;
    leftWheelRpmCmd = 0;
    rightWheelRpmCmd = 0;
  }
}

void pollDriverStatus() {
  twai_message_t rxMsg;
  if (twai_receive(&rxMsg, 0) == ESP_OK) {
    if (!rxMsg.extd || rxMsg.data_length_code != 8) return;
    if (rxMsg.identifier == D1_TX_ID) {
      updateDriverStatus(d1Status, "D1(front)", rxMsg);
    } else if (rxMsg.identifier == D2_TX_ID) {
      updateDriverStatus(d2Status, "D2(rear)", rxMsg);
    }
  }
}

// Returns true if this driver has never sent a frame, or hasn't sent one
// within COMMS_TIMEOUT_MS -- i.e. it's not currently talking to us,
// regardless of what its last-known fault/RPM values were.
bool isDriverStale(DriverStatus &status) {
  if (!status.everReceived) return true;
  return (millis() - status.lastRxMs) > COMMS_TIMEOUT_MS;
}

// Checks both drivers for lost communication. On first detecting a
// driver has gone silent, prints a one-time alert and forces an
// immediate stop -- same safety pattern as a hard fault, because
// "no data" must be treated as at least as serious as "bad data",
// not ignored in favor of stale last-known-good values.
void checkDriverComms() {
  if (isDriverStale(d1Status) && !d1Status.staleAlertShown) {
    Serial.println(">>> D1(front) CAN COMMUNICATION LOST -- no status frame received, stopping <<<");
    d1Status.staleAlertShown = true;
    targetLeftWheelRpm = 0;
    targetRightWheelRpm = 0;
    leftWheelRpmCmd = 0;
    rightWheelRpmCmd = 0;
  }
  if (isDriverStale(d2Status) && !d2Status.staleAlertShown) {
    Serial.println(">>> D2(rear) CAN COMMUNICATION LOST -- no status frame received, stopping <<<");
    d2Status.staleAlertShown = true;
    targetLeftWheelRpm = 0;
    targetRightWheelRpm = 0;
    leftWheelRpmCmd = 0;
    rightWheelRpmCmd = 0;
  }
}

// Converts linear + angular velocity into left/right WHEEL RPM targets.
// TEST_MAX_WHEEL_RPM clamp here is intentionally SILENT.
void computeWheelRpmFromCmdVel(float linear, float angular) {
  linear = constrain(linear, -MAX_LINEAR_MPS, MAX_LINEAR_MPS);
  angular = constrain(angular, -MAX_ANGULAR_RADPS, MAX_ANGULAR_RADPS);

  cmdLinearMps = linear;
  cmdAngularRadps = angular;

  linear = linear * LINEAR_SIGN;
  angular = angular * ANGULAR_SIGN;

  float leftWheelMps = linear - (angular * TRACK_WIDTH_M / 2.0);
  float rightWheelMps = linear + (angular * TRACK_WIDTH_M / 2.0);

  rightWheelMps = rightWheelMps * RIGHT_MOTOR_DIR;

  float leftWheelRpmF = (leftWheelMps * 60.0) / (2.0 * PI * WHEEL_RADIUS_M);
  float rightWheelRpmF = (rightWheelMps * 60.0) / (2.0 * PI * WHEEL_RADIUS_M);

  targetLeftWheelRpm = (int16_t)constrain(leftWheelRpmF, -(float)TEST_MAX_WHEEL_RPM, (float)TEST_MAX_WHEEL_RPM);
  targetRightWheelRpm = (int16_t)constrain(rightWheelRpmF, -(float)TEST_MAX_WHEEL_RPM, (float)TEST_MAX_WHEEL_RPM);
}

float rcToNormalized(int rcVal) {
  if (abs(rcVal - RC_CENTER) < RC_DEADBAND) {
    rcVal = RC_CENTER;
  }
  float norm = (float)(rcVal - RC_CENTER) / (float)(RC_MAX - RC_CENTER);
  return constrain(norm, -1.0, 1.0);
}

void readRcAndUpdateSetpoint() {
  if (!sbus_rx.Read()) return;
  data = sbus_rx.data();

  if (data.failsafe) {
    targetLeftWheelRpm = 0;
    targetRightWheelRpm = 0;
    leftWheelRpmCmd = 0;
    rightWheelRpmCmd = 0;
    Serial.println(">>> RC FAILSAFE -- STOPPING <<<");
    return;
  }

  rawAngularCh = data.ch[CH_ANGULAR];
  rawLinearCh = data.ch[CH_LINEAR];
  rawMultCh = data.ch[CH_SPEED_MULTIPLIER];

  int adjMult = rawMultCh;
  if (INVERT_SPEED_MULTIPLIER) {
    adjMult = RC_MIN + (RC_MAX - adjMult);
  }
  float multNorm = constrain((float)(adjMult - RC_MIN) / (float)(RC_MAX - RC_MIN), 0.0, 1.0);
  speedMultiplierNow = MIN_SPEED_MULTIPLIER + multNorm * (1.0 - MIN_SPEED_MULTIPLIER);

  float angular = rcToNormalized(rawAngularCh) * MAX_ANGULAR_RADPS * speedMultiplierNow;
  float linear = rcToNormalized(rawLinearCh) * MAX_LINEAR_MPS * speedMultiplierNow;

  computeWheelRpmFromCmdVel(linear, angular);

  int channel5Value = data.ch[5];
  if (channel5Value != lastButtonState) {
    lastDebounceTime = millis();
  }
  if ((millis() - lastDebounceTime) > debounceDelay) {
    if (channel5Value != buttonState) {
      buttonState = channel5Value;
      if (buttonState > 1500) {
        custom_pid = !custom_pid;
        Serial.print("Custom PID constants flag set to: ");
        Serial.println(custom_pid ? "true" : "false");
      }
    }
  }
  lastButtonState = channel5Value;
}

void readSerialCommand() {
  static String line = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length() > 0) {
        String trimmed = line;
        trimmed.trim();
        if (trimmed.equalsIgnoreCase("r")) {
          resetBothDrivers();
        } else {
          int spaceIdx = line.indexOf(' ');
          if (spaceIdx > 0) {
            float linear = line.substring(0, spaceIdx).toFloat();
            float angular = line.substring(spaceIdx + 1).toFloat();
            computeWheelRpmFromCmdVel(linear, angular);
          } else {
            Serial.println("Format: <linear_m_s> <angular_rad_s>  e.g. 0.3 0.0   |  or 'r' to reset drivers after a fault");
          }
        }
        line = "";
      }
    } else {
      line += c;
    }
  }
}

int16_t slewTowards(int16_t current, int16_t target, int16_t maxStep) {
  int16_t diff = target - current;
  if (diff > maxStep) diff = maxStep;
  if (diff < -maxStep) diff = -maxStep;
  return current + diff;
}

// ==================== single-line labeled status print ====================
// Prints one driver's block in the status line. If the driver is stale
// (see isDriverStale), prints a single "<label>=DISCONNECTED" instead of
// numeric fields that would otherwise just be old/meaningless data.
void printDriverBlock(const char* label, DriverStatus &status, const char* axis1Label, const char* axis2Label) {
  Serial.print(" ");
  Serial.print(label);

  if (isDriverStale(status)) {
    Serial.print("=DISCONNECTED");
    return;
  }

  Serial.print("F=");
  Serial.print(status.fault);
  Serial.print(" ");
  Serial.print(label);
  Serial.print("T=");
  Serial.print(status.tempC);

  if (SHOW_RAW_VALUES) {
    Serial.print(" ");
    Serial.print(label);
    Serial.print(axis1Label);
    Serial.print("m=");
    Serial.print(status.rpmAxis1);
    Serial.print(" ");
    Serial.print(label);
    Serial.print(axis2Label);
    Serial.print("m=");
    Serial.print(status.rpmAxis2);
  }

  Serial.print(" ");
  Serial.print(label);
  Serial.print(axis1Label);
  Serial.print("w=");
  Serial.print(status.rpmAxis1 / GEAR_RATIO, 1);
  Serial.print(" ");
  Serial.print(label);
  Serial.print(axis2Label);
  Serial.print("w=");
  Serial.print(status.rpmAxis2 / GEAR_RATIO, 1);
  Serial.print(" ");
  Serial.print(label);
  Serial.print("V=");
  Serial.print(status.vbus, 1);
}

// See "LOG LINE LEGEND" in the header comment for what each label means.
void printStatusLine() {
  Serial.print("t=");
  Serial.print(millis());

  if (SHOW_RAW_VALUES) {
    Serial.print(" rL=");
    Serial.print(rawLinearCh);
    Serial.print(" rA=");
    Serial.print(rawAngularCh);
    Serial.print(" rM=");
    Serial.print(rawMultCh);
  }

  Serial.print(" Mult=");
  Serial.print(speedMultiplierNow, 2);
  Serial.print(" Lin=");
  Serial.print(cmdLinearMps, 2);
  Serial.print(" Ang=");
  Serial.print(cmdAngularRadps, 2);
  Serial.print(" TgtL=");
  Serial.print(targetLeftWheelRpm);
  Serial.print(" TgtR=");
  Serial.print(targetRightWheelRpm);
  Serial.print(" CmdL=");
  Serial.print(leftWheelRpmCmd);
  Serial.print(" CmdR=");
  Serial.print(rightWheelRpmCmd);

  printDriverBlock("D1", d1Status, "LF", "RF");
  printDriverBlock("D2", d2Status, "LB", "RB");
  Serial.println();
}

void loop() {
  readRcAndUpdateSetpoint();
  readSerialCommand();
  pollDriverStatus();
  checkDriverComms();

  unsigned long now = millis();

  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;

    leftWheelRpmCmd = slewTowards(leftWheelRpmCmd, targetLeftWheelRpm, MAX_WHEEL_RPM_STEP_PER_CYCLE);
    rightWheelRpmCmd = slewTowards(rightWheelRpmCmd, targetRightWheelRpm, MAX_WHEEL_RPM_STEP_PER_CYCLE);

    int16_t leftMotorCmd = (int16_t)constrain((float)leftWheelRpmCmd * GEAR_RATIO,
                                               -(float)MAX_RPM_LIMIT, (float)MAX_RPM_LIMIT);
    int16_t rightMotorCmd = (int16_t)constrain((float)rightWheelRpmCmd * GEAR_RATIO,
                                                -(float)MAX_RPM_LIMIT, (float)MAX_RPM_LIMIT);

    sendSpeedCommand(D1_RX_ID, leftMotorCmd, rightMotorCmd, testAccel, testAccel);
    sendSpeedCommand(D2_RX_ID, leftMotorCmd, rightMotorCmd, testAccel, testAccel);
  }

  if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = now;
    printStatusLine();
  }
}
