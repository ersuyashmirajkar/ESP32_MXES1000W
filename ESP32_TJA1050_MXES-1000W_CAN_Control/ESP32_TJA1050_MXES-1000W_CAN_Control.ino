/*
  ESP32 -> MXES-1000W: RPM-input serial control with live feedback
  -------------------------------------------------------------------
  Type an RPM value in Serial Monitor and press Enter:
    +2000  -> both motors forward at 2000 RPM setpoint
    -2000  -> both motors reverse at 2000 RPM setpoint
     0     -> stop (safe default on boot)

  Live RPM feedback (from the driver's own status frame) prints
  continuously below your typed input, alongside fault/temp/voltage.

  Both axes always move together, same sign, same RPM -- this is
  NOT differential steering, just a straight bench test.

  ABOUT THE RPM LIMIT BELOW:
    MAX_RPM_LIMIT is set from the CAN PROTOCOL's data type range
    for the speed field (int16, -30000 to +30000 r/min), as stated
    in the MX_CAN-SV3.03-1 communication protocol document.
    THIS IS NOT A VERIFIED SAFE PHYSICAL MAX FOR YOUR MOTOR.
    The manual does not state a physical max RPM for this motor --
    that depends on your motor's kV-equivalent and your actual bus
    voltage (you measured ~48V), which the manual doesn't specify
    either. Do not treat 30000 as a target to reach. Start low,
    increase in small steps, and stop increasing the moment you see
    unusual noise, vibration, current spikes, or heat.

  SAFETY:
    - Type 0 <Enter> any time to stop.
    - Keep the platform lifted or unloaded until you have verified
      direction and closed-loop tracking behave as expected at
      LOW rpm first.
    - Confirm SensorType (Hall vs encoder) is set correctly in the
      USB software before trusting these numbers as true closed-loop
      encoder feedback -- see the discussion in chat about hall vs
      IncBmq. This code cannot detect which sensor mode is active.
*/

#include "driver/twai.h"

#define CAN_TX_GPIO GPIO_NUM_17
#define CAN_RX_GPIO GPIO_NUM_16

#define DRIVER_RX_ID 0x1801E600
#define DRIVER_TX_ID 0x1801E001

// ---- protocol-defined limit, NOT a verified physical safe max ----
const int16_t MAX_RPM_LIMIT = 30000;   // int16 range per MX_CAN-SV3.03-1 doc, section 2.2

int16_t commandRpm = 0;       // current RPM setpoint, same for both axes
uint8_t testAccel = 100;      // acceleration/deceleration byte, unchanged from bring-up test

// ---- gearbox ratio: motor shaft RPM -> wheel/output RPM ----
// Confirmed against tachometer at 500/750 RPM commanded (within ~1%).
// Low-RPM points (50/100/200) showed a mismatch, most likely tachometer
// measurement error at low speed rather than a real ratio problem --
// re-verify with careful repeated low-RPM measurements before trusting
// this ratio below ~250 motor RPM.
const float GEAR_RATIO = 3.33;   // motor_rpm / wheel_rpm

unsigned long lastSendMs = 0;
const unsigned long SEND_INTERVAL_MS = 100; // must stay <=100ms (1.5s watchdog)

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("RPM serial control ready.");
  Serial.print("Type an RPM value from -");
  Serial.print(MAX_RPM_LIMIT);
  Serial.print(" to ");
  Serial.print(MAX_RPM_LIMIT);
  Serial.println(" and press Enter (0 = stop).");
  Serial.println("NOTE: this limit is the CAN protocol's data range, NOT a confirmed safe motor max. Start low.");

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

/*
  ============================================================
  Data0 BYTE -- ALL POSSIBLE COMMANDS (from MX_CAN-SV3.03-1 doc)
  ============================================================
  Data0 controls enable/disable, mode, reset, and coast for BOTH
  axes in a single byte. Below are all documented combinations,
  in plain language, with their hex value.

  --- Bits 0-1: which axis is enabled ---
    00 -> both axis1 and axis2 DISABLED (motors free/off)
    01 -> axis2 ENABLED, axis1 disabled
    10 -> axis2 disabled, axis1 ENABLED
    11 -> BOTH axis1 and axis2 ENABLED   <-- what this code uses now

  --- Bits 6-7: mode, per axis ---
    axis1 mode bit: 0 = torque mode, 1 = speed mode
    axis2 mode bit: 0 = torque mode, 1 = speed mode

  --- Bit 2: reset (optional feature) ---
    0 = reset disabled
    1 = reset enabled -- clears a fault condition

  --- Bit 3: coast (optional feature) ---
    0 = coasting disabled (normal driven stop)
    1 = coasting enabled -- motor freewheels, no active braking/holding

  ------------------------------------------------------------
  READY-TO-USE Data0 VALUES (from the manufacturer's own example
  test code table):
  ------------------------------------------------------------

  0xC3  -> Turn ON both motors, SPEED mode
           (this is what this code sends right now)

  0xC2  -> Turn ON motor1 only, motor2 OFF, SPEED mode
           use this to test/run just one wheel

  0xC1  -> Turn ON motor2 only, motor1 OFF, SPEED mode
           use this to test/run just the other wheel

  0x03  -> Turn ON both motors, TORQUE mode instead of speed mode
           (the speed-value bytes below become a current/torque
            target, NOT an RPM target, if you use this value)

  0x02  -> Turn ON motor1 only, TORQUE mode

  0x01  -> Turn ON motor2 only, TORQUE mode

  0x04  -> RESET command
           sends a reset without changing enable state --
           use this after a fault to clear it before re-enabling

  0x08  -> COAST command
           lets both motors freewheel (no active holding torque) --
           NOT the same as stopping via a 0 RPM setpoint, which
           actively holds position/speed at zero instead of
           letting the wheels spin freely

  ------------------------------------------------------------
  HOW TO USE ONE OF THESE:
  Change the value assigned to msg.data[0] inside sendSpeedCommand()
  below. Everything else (speed setpoint bytes, accel bytes) keeps
  the same structure regardless of which Data0 value you pick.

  NOTE: whether reset (0x04) can be safely combined with an enable
  bit in the same byte (e.g. 0x07) is not shown in the manual's
  example table -- only the standalone values above are documented.
  Test carefully and watch the fault code if you try combining them.
  ============================================================
*/
void sendSpeedCommand(int16_t axis1Rpm, int16_t axis2Rpm, uint8_t accel) {
  twai_message_t msg;
  msg.identifier = DRIVER_RX_ID;
  msg.extd = 1;
  msg.rtr = 0;
  msg.data_length_code = 8;

  msg.data[0] = 0xC3;   // both axes enabled, speed mode
  msg.data[1] = (axis2Rpm >> 8) & 0xFF;
  msg.data[2] = axis2Rpm & 0xFF;
  msg.data[3] = accel;
  msg.data[4] = (axis1Rpm >> 8) & 0xFF;
  msg.data[5] = axis1Rpm & 0xFF;
  msg.data[6] = accel;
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
      uint8_t fault = rxMsg.data[0];
      uint8_t tempC = rxMsg.data[1];
      int16_t rpm2 = (rxMsg.data[2] << 8) | rxMsg.data[3];   // motor-shaft RPM, M2
      int16_t rpm1 = (rxMsg.data[4] << 8) | rxMsg.data[5];   // motor-shaft RPM, M1
      uint16_t vBus_x0_1V = (rxMsg.data[6] << 8) | rxMsg.data[7];

      float wheelRpm1 = rpm1 / GEAR_RATIO;
      float wheelRpm2 = rpm2 / GEAR_RATIO;

      Serial.print("Setpoint=");
      Serial.print(commandRpm);
      Serial.print("rpm  Fault=");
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
        Serial.println(">>> NON-ZERO FAULT -- sending stop <<<");
        commandRpm = 0;
      }
    }
  }
}

void readSerialCommand() {
  static String line = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length() > 0) {
        long val = line.toInt();
        val = constrain(val, -(long)MAX_RPM_LIMIT, (long)MAX_RPM_LIMIT);
        commandRpm = (int16_t)val;
        Serial.print("New RPM setpoint: ");
        Serial.println(commandRpm);
        line = "";
      }
    } else {
      line += c;
    }
  }
}

void loop() {
  readSerialCommand();

  unsigned long now = millis();
  if (now - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = now;
    // both axes same sign, same RPM: +ve = both forward, -ve = both reverse
    sendSpeedCommand(commandRpm, commandRpm, testAccel);
  }
  pollAndPrintStatus();
}