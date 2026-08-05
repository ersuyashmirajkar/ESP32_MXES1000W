/*
  ============================================================================
  ESP32 <-> MXES-1000W: SINGLE-DRIVER CAN DIAGNOSTIC / BRING-UP TOOL
  ============================================================================
  Purpose: exercise every documented CAN command mode against ONE driver,
  for hardware bring-up, protocol verification, and troubleshooting --
  NOT the finalized driving stack (see the multi-driver skid-steer
  firmware + its own README for that).

  UNITS -- read this before typing any number
  ----------------------------------------------------------------------------
  Numeric input here is sent DIRECTLY as the CAN protocol's raw setpoint
  field -- MOTOR-SHAFT units, not wheel/gearbox-output units. This is
  intentional for a low-level diagnostic tool: it exercises the driver's
  actual protocol field directly, with no kinematics or gear conversion
  in the way. wheelRpm is still shown in the feedback line for reference
  (derived via GEAR_RATIO), but everything you TYPE is motor-shaft units.

  In SPEED mode, that field is motor-shaft RPM.
  In TORQUE mode, that field is current in Amps -- NOT RPM. Typing "2000"
  in torque mode would request 2000A, which is absurd for this driver
  (100A rated). Use SMALL values (single digits) when testing torque mode.

  GEAR_RATIO = 5, confirmed with the vendor and cross-checked with a
  physical tachometer at the wheel. (Corrected from an earlier bench
  measurement of 3.33, which was superseded once the vendor confirmed
  the actual ratio and low-speed tachometer readings were found to be
  the less reliable measurement, not the ratio itself.)

  ACCELERATION / REGEN WARNING
  ----------------------------------------------------------------------------
  The vendor states acceleration/deceleration is "locked for gearbox
  safety." Bench testing on the main driving stack showed this is
  incomplete: raising the accel byte (testAccel) to 200-255 caused an
  OVERVOLTAGE fault (not Overcurrent) during fast direction reversals --
  the signature of regenerative braking pushing energy back into the bus
  faster than it can absorb. testAccel=100 is the tested-safe value.
  Do not raise it here without watching closely for Overvoltage,
  especially when testing direction reversals in this tool.

  KNOWN OPEN ISSUE -- reset does not clear Overvoltage
  ----------------------------------------------------------------------------
  On the main driving stack, the documented CAN reset frame (Data0=0x04),
  even held/re-asserted for 400ms, did NOT clear an Overvoltage fault --
  only a full power cycle did. The protocol document marks reset as
  "(Optional) -- if the user requires this feature, please specify in
  advance," suggesting it may not be enabled on this driver's firmware,
  or Overvoltage may be a hardware-latched fault by design. This tool's
  'r' command sends the correct documented frame, but its effectiveness
  for Overvoltage specifically is UNCONFIRMED. Status: pending vendor.
  Use this tool to help test/isolate the question if useful (e.g. does
  reset clear other fault types like CAN Communication Failure? See the
  command menu below).

  HARDWARE
  ----------------------------------------------------------------------------
  ESP32 DevKit V1, GPIO17=TWAI TX, GPIO16=TWAI RX, through a level shifter
  and TJA1050 transceiver to ONE MXES-1000W driver. CAN bus 500kbps,
  29-bit extended frames. Driver RX ID 0x1801E600, TX ID 0x1801E001
  (factory defaults -- if testing the SECOND driver from your pair,
  change DRIVER_RX_ID/DRIVER_TX_ID below to its reprogrammed IDs instead).

  COMMAND MENU (type in Serial Monitor, press Enter)
  ----------------------------------------------------------------------------
    <number>   Set the raw setpoint (motor-shaft RPM in speed mode, Amps
               in torque mode) for whichever axes are currently enabled.
               e.g. "500" or "-500". "0" stops (setpoint zero, still enabled).
    b          Both axes enabled, SPEED mode      (Data0=0xC3)
    1          Axis1 only enabled, SPEED mode     (Data0=0xC2)
    2          Axis2 only enabled, SPEED mode     (Data0=0xC1)
    t          Both axes enabled, TORQUE mode     (Data0=0x03)
    x          Axis1 only enabled, TORQUE mode    (Data0=0x02)
    y          Axis2 only enabled, TORQUE mode    (Data0=0x01)
    r          RESET  (Data0=0x04) -- see "known open issue" above
    c          COAST  (Data0=0x08) -- freewheel, no active hold
    d          DISABLE both axes (Data0=0x00 -- inferred from the bit
               definitions, not shown as a standalone example in the
               manufacturer's table; watch fault code after using this)
    h          Show this menu again

  SAFETY
  ----------------------------------------------------------------------------
  - Keep the motor free to spin or securely mounted before testing.
  - Start with small setpoints. This tool intentionally allows the full
    protocol range (+-30000) because its purpose is probing driver
    behavior -- there is no hard software ceiling like the finalized
    driving stack has. A warning prints if you exceed a suggested
    cautious testing threshold, but it does NOT block the command.
  - Watch the fault field after every mode change and every setpoint --
    this tool is meant to surface driver behavior, including faults,
    not hide them.
  ============================================================================
*/

#include "driver/twai.h"

#define CAN_TX_GPIO GPIO_NUM_17
#define CAN_RX_GPIO GPIO_NUM_16

#define DRIVER_RX_ID 0x1801E600
#define DRIVER_TX_ID 0x1801E001

// Protocol's raw data-type range (int16). NOT a verified physical safe
// max -- see header. This tool does not hard-clamp to a lower value,
// unlike the finalized driving stack, because its purpose is probing.
const int16_t MAX_RPM_LIMIT = 30000;

// Soft warning threshold only -- prints a caution, does not block.
const int16_t SUGGESTED_SAFE_TEST_MAX = 300;

const float GEAR_RATIO = 5.0;   // motor_shaft_rpm = wheel_rpm * GEAR_RATIO -- vendor+tachometer confirmed

int16_t commandValue = 0;      // raw setpoint: motor-shaft RPM (speed mode) or Amps (torque mode)
uint8_t testAccel = 100;       // see header warning before raising this
uint8_t currentData0 = 0xC3;   // current mode byte, changed via command menu

unsigned long lastSendMs = 0;
const unsigned long SEND_INTERVAL_MS = 100;   // must stay <=100ms (1.5s watchdog)

// ---- communication-loss detection ----
const unsigned long COMMS_TIMEOUT_MS = 500;
unsigned long lastRxMs = 0;
bool everReceived = false;
bool staleAlertShown = false;

void printMenu() {
  Serial.println("---- COMMAND MENU ----");
  Serial.println("<number>  set setpoint (motor-shaft RPM in speed mode, Amps in torque mode)");
  Serial.println("b  both axes, SPEED mode (0xC3)     1  axis1 only, SPEED (0xC2)   2  axis2 only, SPEED (0xC1)");
  Serial.println("t  both axes, TORQUE mode (0x03)    x  axis1 only, TORQUE (0x02)  y  axis2 only, TORQUE (0x01)");
  Serial.println("r  RESET (0x04)   c  COAST (0x08)   d  DISABLE both (0x00, inferred)   h  show this menu");
  Serial.println("-----------------------");
}

const char* data0ModeText(uint8_t d0) {
  switch (d0) {
    case 0xC3: return "SPEED_BOTH";
    case 0xC2: return "SPEED_AXIS1";
    case 0xC1: return "SPEED_AXIS2";
    case 0x03: return "TORQUE_BOTH";
    case 0x02: return "TORQUE_AXIS1";
    case 0x01: return "TORQUE_AXIS2";
    case 0x04: return "RESET";
    case 0x08: return "COAST";
    case 0x00: return "DISABLED(inferred)";
    default:   return "UNKNOWN";
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("MXES-1000W single-driver CAN diagnostic tool ready.");
  printMenu();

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
}

// Sends the current mode byte (currentData0) with the current setpoint
// applied to both axis fields -- for single-axis modes, the disabled
// axis's field is ignored by the driver but sent as the same value
// for simplicity; it has no effect since that axis isn't enabled.
void sendCommand() {
  twai_message_t msg;
  msg.identifier = DRIVER_RX_ID;
  msg.extd = 1;
  msg.rtr = 0;
  msg.data_length_code = 8;

  msg.data[0] = currentData0;
  msg.data[1] = (commandValue >> 8) & 0xFF;
  msg.data[2] = commandValue & 0xFF;
  msg.data[3] = testAccel;
  msg.data[4] = (commandValue >> 8) & 0xFF;
  msg.data[5] = commandValue & 0xFF;
  msg.data[6] = testAccel;
  msg.data[7] = 0x04;

  twai_transmit(&msg, pdMS_TO_TICKS(20));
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

void pollAndPrintStatus() {
  twai_message_t rxMsg;
  if (twai_receive(&rxMsg, 0) == ESP_OK) {
    if (rxMsg.extd && rxMsg.identifier == DRIVER_TX_ID && rxMsg.data_length_code == 8) {
      lastRxMs = millis();
      everReceived = true;
      staleAlertShown = false;

      uint8_t fault = rxMsg.data[0];
      uint8_t tempC = rxMsg.data[1];
      int16_t rpm2 = (rxMsg.data[2] << 8) | rxMsg.data[3];
      int16_t rpm1 = (rxMsg.data[4] << 8) | rxMsg.data[5];
      uint16_t vBus_x0_1V = (rxMsg.data[6] << 8) | rxMsg.data[7];

      float wheelRpm1 = rpm1 / GEAR_RATIO;
      float wheelRpm2 = rpm2 / GEAR_RATIO;

      Serial.print("Mode=");
      Serial.print(data0ModeText(currentData0));
      Serial.print("  Setpoint=");
      Serial.print(commandValue);
      Serial.print("  Fault=");
      Serial.print(fault);
      Serial.print(" (");
      Serial.print(faultText(fault));
      Serial.print(")  Temp=");
      Serial.print(tempC);
      Serial.print("C  M1_motorRpm=");
      Serial.print(rpm1);
      Serial.print("  M1_wheelRpm=");
      Serial.print(wheelRpm1, 1);
      Serial.print("  M2_motorRpm=");
      Serial.print(rpm2);
      Serial.print("  M2_wheelRpm=");
      Serial.print(wheelRpm2, 1);
      Serial.print("  Vbus=");
      Serial.print(vBus_x0_1V / 10.0, 1);
      Serial.println("V");

      if (fault != 0) {
        Serial.println(">>> NON-ZERO FAULT -- sending stop (setpoint 0) <<<");
        commandValue = 0;
      }
    }
  }
}

// Checks for CAN communication loss -- if no status frame has arrived
// within COMMS_TIMEOUT_MS, the driver is treated as disconnected/not
// talking, and a one-time alert prints. Recovers automatically on the
// next received frame.
void checkComms() {
  bool stale = (!everReceived) || (millis() - lastRxMs > COMMS_TIMEOUT_MS);
  if (stale && !staleAlertShown) {
    Serial.println(">>> DRIVER CAN COMMUNICATION LOST -- no status frame received <<<");
    staleAlertShown = true;
    commandValue = 0;
  }
}

void handleCommandChar(char c) {
  switch (c) {
    case 'b': case 'B': currentData0 = 0xC3; Serial.println("Mode -> SPEED_BOTH (0xC3)"); break;
    case '1':            currentData0 = 0xC2; Serial.println("Mode -> SPEED_AXIS1 (0xC2)"); break;
    case '2':            currentData0 = 0xC1; Serial.println("Mode -> SPEED_AXIS2 (0xC1)"); break;
    case 't': case 'T':  currentData0 = 0x03; Serial.println("Mode -> TORQUE_BOTH (0x03) -- setpoint is now AMPS, use small values"); break;
    case 'x': case 'X':  currentData0 = 0x02; Serial.println("Mode -> TORQUE_AXIS1 (0x02) -- setpoint is now AMPS"); break;
    case 'y': case 'Y':  currentData0 = 0x01; Serial.println("Mode -> TORQUE_AXIS2 (0x01) -- setpoint is now AMPS"); break;
    case 'r': case 'R':  currentData0 = 0x04; Serial.println("Sending RESET (0x04) -- see header note on Overvoltage limitation"); sendCommand(); break;
    case 'c': case 'C':  currentData0 = 0x08; Serial.println("Sending COAST (0x08) -- freewheel"); sendCommand(); break;
    case 'd': case 'D':  currentData0 = 0x00; Serial.println("Mode -> DISABLED (0x00, inferred from bit definitions -- watch fault code)"); break;
    case 'h': case 'H':  printMenu(); break;
    default: break;
  }
}

void readSerialCommand() {
  static String line = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length() > 0) {
        char first = line.charAt(0);
        bool isNumeric = (isDigit(first) || first == '-' );
        if (isNumeric) {
          long val = line.toInt();
          val = constrain(val, -(long)MAX_RPM_LIMIT, (long)MAX_RPM_LIMIT);
          commandValue = (int16_t)val;
          if (abs(commandValue) > SUGGESTED_SAFE_TEST_MAX) {
            Serial.print("CAUTION: |");
            Serial.print(commandValue);
            Serial.print("| exceeds the suggested cautious testing threshold (");
            Serial.print(SUGGESTED_SAFE_TEST_MAX);
            Serial.println("). Not blocked, but increase gradually and watch for faults.");
          }
          Serial.print("New setpoint: ");
          Serial.println(commandValue);
        } else if (line.length() == 1) {
          handleCommandChar(first);
        } else {
          Serial.println("Unrecognized input. Type 'h' for the command menu.");
        }
        line = "";
      }
    } else {
      line += c;
    }
  }
}

void loop() {
  readSerialCommand();
  checkComms();

  unsigned long now = millis();
  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;
    sendCommand();
  }
  pollAndPrintStatus();
}
