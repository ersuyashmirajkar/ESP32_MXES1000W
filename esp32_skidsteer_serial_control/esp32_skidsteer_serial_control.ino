/*
  ============================================================================
  ESP32 SKID-STEER SERIAL CONTROLLER -- 4 motors, 2 MXES-1000W drivers over CAN
  ============================================================================

  WHAT THIS DOES
  ----------------------------------------------------------------------------
  This is the SERIAL-ONLY control variant. No RC/SBUS receiver involved --
  you type linear and angular velocity directly into Serial Monitor and
  the robot drives accordingly. Everything else (CAN driver handling,
  kinematics, safety systems, logging, reset, comms-loss detection) is
  identical to the RC variant of this stack.

  Type: <linear_m_s> <angular_rad_s>  then press Enter.
  Example: 0.3 0.0   -> straight forward
           0.0 0.5   -> spin in place (turn only)
           0.3 0.2   -> forward + turning left
           0 0       -> stop
  Type: r   -> reset both drivers after a fault (see Section 8-equivalent
               notes below -- known limitation with Overvoltage faults)

  HARDWARE / WIRING
  ----------------------------------------------------------------------------
  - ESP32 DevKit V1 (no SBUS receiver needed for this variant)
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
  confirmed against actual wiring. Every left/right command crosses both
  drivers.)

  UNITS -- READ BEFORE CHANGING ANYTHING
  ----------------------------------------------------------------------------
  This robot uses geared hub motors. The driver's CAN protocol natively
  speaks MOTOR-SHAFT RPM (that's what the Hall sensors measure, mounted
  before the gearbox). Everywhere in THIS code except the final CAN-send
  line, values are in WHEEL (gearbox output) RPM instead, because that's
  the real-world speed that matters.
      motor_shaft_rpm = wheel_rpm * GEAR_RATIO
      wheel_rpm       = motor_shaft_rpm / GEAR_RATIO
  GEAR_RATIO = 5, confirmed with the vendor and cross-checked with a
  physical tachometer at the wheel.

  CALIBRATION -- CONFIRMED VALUES, DON'T RE-GUESS THESE
  ----------------------------------------------------------------------------
  - Direction corrections (RIGHT_MOTOR_DIR, ANGULAR_SIGN, LINEAR_SIGN):
    confirmed empirically on the bench by commanding known simple motions
    (pure forward, pure turn) and observing actual robot behavior. If you
    ever change wheel/motor mounting, re-verify these the same way.
  - WHEEL_DIAMETER_M, TRACK_WIDTH_M: physically measured.
  - GEAR_RATIO: vendor-confirmed + tachometer cross-checked.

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
  config). testAccel=100 is the tested-safe value. Do not raise it
  without re-validating carefully (wheels off the ground, watching
  specifically for Overvoltage during reversals).

  KNOWN OPEN ISSUE -- RESET DOES NOT CLEAR OVERVOLTAGE FAULTS
  ----------------------------------------------------------------------------
  Sending the CAN reset frame (Data0=0x04), even held/re-asserted for
  RESET_HOLD_MS to rule out a timing race, has NOT been confirmed to
  clear an Overvoltage fault -- only a full power cycle has been
  confirmed to work for that specific fault class. The protocol
  document marks the reset bit "(Optional) -- if required, please
  specify in advance," suggesting it may need explicit vendor
  activation. Status: unresolved, pending vendor confirmation. Treat a
  power cycle as the expected recovery for Overvoltage until clarified.

  HOW THE OUTPUT CLAMP WORKS
  ----------------------------------------------------------------------------
  TEST_MAX_WHEEL_RPM is the single authoritative hardware safety limit --
  it clamps each wheel's final computed RPM, AFTER linear and angular
  combine, right before that value leaves this code. MAX_LINEAR_MPS/
  MAX_ANGULAR_RADPS exist as a separate, non-safety-critical input layer.
  The clamp is SILENT by design (no warning printed when it engages).

  COMMUNICATION LOSS DETECTION
  ----------------------------------------------------------------------------
  If no status frame arrives from a driver within COMMS_TIMEOUT_MS
  (500ms, well under the driver's own 1.5s watchdog), that driver is
  treated as disconnected: immediate stop, one-time alert, and its
  entire block in the status line is replaced with "D1=DISCONNECTED"
  (or D2) instead of showing stale numbers. Reconnecting clears this
  automatically on the next received frame.

  LOG LINE LEGEND (labels as they appear, left to right)
  ----------------------------------------------------------------------------
    t         = milliseconds since boot
    Lin       = commanded linear velocity, m/s (as typed)
    Ang       = commanded angular velocity, rad/s (as typed)
    TgtL TgtR = target wheel RPM (left/right), before the slew ramp
    CmdL CmdR = actual commanded wheel RPM (left/right), after the slew ramp
    D1F D1T   = Driver 1 (front) fault code, temperature (C) --
                OR "D1=DISCONNECTED" if no frame received within COMMS_TIMEOUT_MS
    D1LFm D1RFm = [raw only, if SHOW_RAW_VALUES=true] Driver 1 raw motor-shaft RPM, LF/RF
    D1LFw D1RFw = Driver 1 wheel RPM (feedback, gear-corrected), LF/RF
    D1V       = Driver 1 bus voltage
    D2...     = same fields for Driver 2 (rear), LB/RB

  SAFETY
  ----------------------------------------------------------------------------
  - Any non-zero driver fault forces an IMMEDIATE stop, bypassing the
    slew-rate ramp entirely.
  - Communication loss from either driver forces an IMMEDIATE stop.
  - There is NO RC failsafe in this variant -- there is no RC. If serial
    input stops arriving, the last commanded value keeps being sent
    repeatedly (this is standard CAN watchdog behavior: the driver needs
    fresh frames every <=1.5s or it stops on its own, but this ESP32 code
    does not independently time out a "no new serial command" condition
    the way the RC variant times out a lost transmitter). If you need an
    equivalent safety behavior for serial/host-side control loss, that
    would need to be added explicitly -- not present in this variant.
  - TEST_MAX_WHEEL_RPM=200 commands up to 200*GEAR_RATIO=1000 motor-shaft
    RPM -- ramp up to this gradually across multiple tests.

  HOW TO USE
  ----------------------------------------------------------------------------
  1. Flash this sketch via Arduino IDE (ESP32 board package installed).
  2. Open Serial Monitor at 115200 baud, line ending set to Newline (or
     Both NL & CR).
  3. Type "<linear_m_s> <angular_rad_s>" and press Enter, e.g. "0.3 0.0".
  4. With wheels off the ground first: verify forward/reverse direction,
     turn direction, and that "0 0" actually stops both sides.
  5. Only after that checks out, proceed to loaded/ground testing,
     starting at a reduced TEST_MAX_WHEEL_RPM and increasing gradually.

  RESETTING A FAULTED DRIVER
  ----------------------------------------------------------------------------
  Type "r" (just the letter) and press Enter. Sends the documented RESET
  frame to both drivers and zeroes local setpoints. Check D1F/D2F have
  actually returned to 0 in the next log line before resuming -- see the
  "KNOWN OPEN ISSUE" note above regarding Overvoltage specifically.
  ============================================================================
*/

#include "driver/twai.h"

// ==================== CAN / TWAI ====================
#define CAN_TX_GPIO GPIO_NUM_17
#define CAN_RX_GPIO GPIO_NUM_16

#define D1_RX_ID 0x1801E600   // Driver A (front): LF, RF
#define D1_TX_ID 0x1801E001
#define D2_RX_ID 0x1801E610   // Driver B (rear): LB, RB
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
// safety limit, applied per wheel AFTER kinematics. See header notes.
const int16_t TEST_MAX_WHEEL_RPM = 200;

uint8_t testAccel = 100;   // accel/decel byte per frame -- see header notes on Overvoltage

const int16_t MAX_WHEEL_RPM_STEP_PER_CYCLE = 8;   // software slew-rate limit, wheel-RPM units per send cycle

// ==================== logging ====================
const bool SHOW_RAW_VALUES = false;   // true = also print raw motor-shaft RPM

// ==================== timing ====================
const unsigned long SEND_INTERVAL_MS = 100;
const unsigned long PRINT_INTERVAL_MS = 200;

// If no status frame arrives from a driver within this window, it's
// treated as disconnected/not communicating.
const unsigned long COMMS_TIMEOUT_MS = 500;

unsigned long lastSendMs = 0;
unsigned long lastPrintMs = 0;

// Reset hold window
unsigned long resetHoldUntilMs = 0;
const unsigned long RESET_HOLD_MS = 400;

// ==================== state: cmd_vel pipeline (wheel-RPM units) ====================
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
  unsigned long lastRxMs = 0;
  bool staleAlertShown = false;
};
DriverStatus d1Status;   // front: axis1=LF, axis2=RF
DriverStatus d2Status;   // rear:  axis1=LB, axis2=RB

void setup() {
  Serial.begin(115200);
  delay(500);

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

  Serial.println("Skid-steer SERIAL control ready.");
  Serial.println("Type: <linear_m_s> <angular_rad_s>  e.g. 0.3 0.0   |  'r' to reset drivers after a fault");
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
// Byte pattern matches the manufacturer's documented reset example exactly.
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

// Resets both drivers, holds the reset assertion for RESET_HOLD_MS (during
// which normal speed commands are paused -- see loop()), and zeroes local
// setpoints so the robot doesn't immediately re-command a stale speed.
void resetBothDrivers() {
  resetHoldUntilMs = millis() + RESET_HOLD_MS;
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
  status.staleAlertShown = false;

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

bool isDriverStale(DriverStatus &status) {
  if (!status.everReceived) return true;
  return (millis() - status.lastRxMs) > COMMS_TIMEOUT_MS;
}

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

// Serial input is now the ONLY control input (no RC fallback -- this IS
// the primary interface in this variant).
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
            computeWheelRpmFromCmdVel(-(linear), angular);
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
  readSerialCommand();
  pollDriverStatus();
  checkDriverComms();

  unsigned long now = millis();

  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;

    if (now < resetHoldUntilMs) {
      // Still inside the post-reset hold window: keep asserting reset,
      // don't send a normal speed command yet.
      sendResetCommand(D1_RX_ID);
      sendResetCommand(D2_RX_ID);
    } else {
      leftWheelRpmCmd = slewTowards(leftWheelRpmCmd, targetLeftWheelRpm, MAX_WHEEL_RPM_STEP_PER_CYCLE);
      rightWheelRpmCmd = slewTowards(rightWheelRpmCmd, targetRightWheelRpm, MAX_WHEEL_RPM_STEP_PER_CYCLE);

      int16_t leftMotorCmd = (int16_t)constrain((float)leftWheelRpmCmd * GEAR_RATIO,
                                                 -(float)MAX_RPM_LIMIT, (float)MAX_RPM_LIMIT);
      int16_t rightMotorCmd = (int16_t)constrain((float)rightWheelRpmCmd * GEAR_RATIO,
                                                  -(float)MAX_RPM_LIMIT, (float)MAX_RPM_LIMIT);

      sendSpeedCommand(D1_RX_ID, leftMotorCmd, rightMotorCmd, testAccel, testAccel);
      sendSpeedCommand(D2_RX_ID, leftMotorCmd, rightMotorCmd, testAccel, testAccel);
    }
  }

  if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = now;
    printStatusLine();
  }
}
