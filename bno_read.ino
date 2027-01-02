// ESP32-S3 WROOM-1
// BNO055 communication over UART

#include <Arduino.h>
#include "config.h"

// Timing states
unsigned long lastBlinkMs       = 0;
unsigned long lastReadMs        = 0;
unsigned long lastInitAttemptMs = 0;
unsigned long lastModeCheckMs   = 0;

// Status states
bool ledState     = false;
bool imuReady     = false;
uint8_t failCount = 0;

/**
 * @brief Reads a specified register
 *
 * @param reg    Register address to read
 * @param data   Buffer where the received data is stored.
 *               Must have enough space to hold `len` bytes.
 * @param len    Number of bytes to read
 *
 * @return true  Valid response, all requested bytes are read
 * @return false Error, invalid response, or timeout
 *
 * @note Uses Serial1 for communication with the sensor
 * @note Discards previously buffered UART data before transmitting
 * @note Unexpected trailing response data is discarded on the next transaction
 * @note Aborts the transaction if it exceeds UART_TIMEOUT_MS
 */
bool bnoRead(uint8_t reg, uint8_t* data, uint8_t len) {
  while (Serial1.available()) Serial1.read();

  uint8_t cmd[] = {UART_START_BYTE, UART_CMD_READ, reg, len};

  Serial1.write(cmd, sizeof(cmd));
  Serial1.flush();

  unsigned long startMs = millis();

  // Wait for the response header and length
  while (Serial1.available() < 2) {
    if (millis() - startMs > UART_TIMEOUT_MS) {
      Serial.printf("\t\t\tRead 0x%02X: Timeout\n", reg);
      return false;
    }
    delay(1);
  }

  uint8_t header = Serial1.read();
  uint8_t count  = Serial1.read();

  // Check for a sensor-reported error
  if (header == UART_RESP_STATUS) {
    Serial.printf("\t\t\tRead 0x%02X: Error 0x%02X\n", reg, count);
    return false;
  }

  // Validate the response header and payload length
  if (header != UART_RESP_READ || count != len) {
    Serial.printf("\t\t\tRead 0x%02X: Invalid Response %02X %02X\n",
                  reg, header, count);
    return false;
  }

  // Read the response payload
  for (uint8_t i = 0; i < len; i++) {
    while (!Serial1.available()) {
      if (millis() - startMs > UART_TIMEOUT_MS) {
        Serial.printf("\t\t\tRead 0x%02X: Data Timeout\n", reg);
        return false;
      }
      delay(1);
    }

    data[i] = Serial1.read();
  }

  return true;
}

/**
 * @brief Writes a single byte to a specified register
 *
 * Sends a register write command and waits for the sensors response
 * The response is validated to determine whether the write was successful
 *
 * Command format:
 *   [0xAA] [0x00] [register] [0x01] [value]
 *
 * Expected response:
 *   Success: [0xEE] [0x01]
 *
 * @param reg   Register address to write to
 * @param value Byte value to write to the register
 *
 * @return true  Sensor acknowledges the write
 * @return false Response is invalid or timeout
 *
 * @note Uses Serial1 for communication with the sensor
 * @note Discards previously buffered UART data before transmitting
 * @note Aborts the transaction if it exceeds UART_TIMEOUT_MS
 */
bool bnoWrite(uint8_t reg, uint8_t value) {
  while (Serial1.available()) Serial1.read();

  uint8_t cmd[] = {UART_START_BYTE, UART_CMD_WRITE, reg, 0x01, value};

  Serial1.write(cmd, sizeof(cmd));
  Serial1.flush();

  unsigned long startMs = millis();

  // Wait for the response header and status
  while (Serial1.available() < 2) {
    if (millis() - startMs > UART_TIMEOUT_MS) {
      Serial.printf("\t\t\tWrite 0x%02X: Timeout\n", reg);
      return false;
    }
    delay(1);
  }

  uint8_t header = Serial1.read();
  uint8_t status = Serial1.read();

  // Check for a successful write acknowledgement
  if (header == UART_RESP_STATUS && status == UART_STATUS_OK) {
    Serial.printf("\t\t\tWrite 0x%02X = 0x%02X: OK\n", reg, value);
    return true;
  }

  // Unexpected response
  Serial.printf("\t\t\tWrite 0x%02X = 0x%02X: FAIL (%02X %02X)\n", reg, value, header, status);

  return false;
}

/**
 * @brief Reads and prints a single register
 *
 * Uses bnoRead() to retrieve one byte from the specified register.
 * The register value is printed in hexadecimal if the read succeeds.
 *
 * @param name Label used to identify the register in the serial output
 * @param reg  Register address to read
 *
 * @return true  Read successfully
 * @return false Read fail
 */
bool printRegister(const char* name, uint8_t reg) {
  uint8_t value = 0;

  if (!bnoRead(reg, &value, 1)) {
    Serial.printf("\t\t%s: Read Failed\n", name);
    return false;
  }

  Serial.printf("\t\t%s: 0x%02X\n", name, value);
  return true;
}

/**
 * @brief Hardware resets the BNO055 using its RST pin
 */
void resetBNO055() {
  pinMode(PIN_BNO_RST, OUTPUT);

  digitalWrite(PIN_BNO_RST, LOW);
  delay(BNO_RESET_PULSE_MS);

  digitalWrite(PIN_BNO_RST, HIGH);
  delay(BNO_BOOT_MS);
}

/**
 * @brief Initializes the BNO055 sensor
 *
 * Initialization sequence:
 *  1. Verify CHIP_ID
 *  2. Enter CONFIG mode
 *  3. Select register page 0
 *  4. Configure normal power mode
 *  5. Configure measurement units
 *  6. Enter NDOF mode
 *  7. Verify the selected operating mode
 *
 * @return true  Sensor successfully initialized
 * @return false Communication fails or unsuccessful configuration
 */
bool initializeBNO055() {
  Serial.println("\n> Initializing IMU Connection");

  // 1. Verify CHIP_ID
  uint8_t chipId = 0;

  Serial.println("\tVerifying sensor identification");

  if (!bnoRead(REG_CHIP_ID, &chipId, 1)) {
    Serial.println("\t\tFailed: CHIP_ID communication");
    return false;
  }

  Serial.printf("\t\tCHIP_ID = 0x%02X\n", chipId);

  if (chipId != BNO055_CHIP_ID) {
    Serial.println("\t\tFailed: Invalid chip ID");
    return false;
  }

  // 2. Enter CONFIG mode
  Serial.println("\tEntering CONFIG mode");

  if (!bnoWrite(REG_OPR_MODE, MODE_CONFIG)) {
    Serial.println("\t\tFailed: CONFIG mode write");
    return false;
  }

  delay(CONFIG_SWITCH_MS);

  if (!printRegister("OPR_MODE after CONFIG", REG_OPR_MODE)) {
    return false;
  }

  // 3. Select register page 0
  Serial.println("\tSelecting register page 0");

  if (!bnoWrite(REG_PAGE_ID, PAGE_0)) {
    Serial.println("\t\tFailed: PAGE_ID write");
    return false;
  }

  // 4. Configure normal power mode
  Serial.println("\tConfiguring power mode");

  if (!bnoWrite(REG_PWR_MODE, PWR_NORMAL)) {
    Serial.println("\t\tFailed: PWR_MODE write");
    return false;
  }

  delay(POWER_MODE_MS);

  // 5. Configure measurement units
  Serial.println("\tConfiguring measurement units");

  if (!bnoWrite(REG_UNIT_SEL, UNITS_DEFAULT)) {
    Serial.println("\t\tFailed: UNIT_SEL write");
    return false;
  }

  // 6. Enter NDOF mode
  Serial.println("\tEntering NDOF mode");

  if (!bnoWrite(REG_OPR_MODE, MODE_NDOF)) {
    Serial.println("\t\tFailed: NDOF mode write");
    return false;
  }

  delay(NDOF_SWITCH_MS);

  // 7. Verify operating mode
  Serial.println("\tVerifying operating mode");

  uint8_t mode = 0;

  if (!bnoRead(REG_OPR_MODE, &mode, 1)) {
    Serial.println("\t\tFailed: Cannot verify NDOF mode");
    return false;
  }

  Serial.printf("\t\tOPR_MODE = 0x%02X\n", mode);

  if (mode != MODE_NDOF) {
    Serial.println("\t\tFailed: Sensor did not enter NDOF mode");
    return false;
  }

  Serial.println("\tSuccess: BNO055 initialized");

  return true;
}

/**
 * @brief Combines two bytes into a signed 16-bit value
 *
 * @param lsb Lower register byte
 * @param msb Higher register byte
 *
 * @return Signed 16-bit value
 */
int16_t combineInt16(uint8_t lsb, uint8_t msb) {
  return (int16_t)(
    (uint16_t)lsb | ((uint16_t)msb << 8)
  );
}

/**
 * @brief Reads and prints orientation, linear accel, and calibration data
 *
 * Quaternion order:      [w] [x] [y] [z], 2 bytes each
 * Linear accel order:    [x] [y] [z], 2 bytes each
 * Calibration byte:      [SYS:2] [GYR:2] [ACC:2] [MAG:2], 3 is fully calibrated
 *
 * @return true  Reads success, packet sent
 * @return false Any read fails
 *
 * @note accel is in m/s^2 without gravity
 * @note t is in milliseconds since the ESP32 booted
 */
bool readSensorData() {
  uint8_t data[8];
  uint8_t calib = 0;

  if (!bnoRead(REG_QUAT, data, 8)) return false;
  float qw = combineInt16(data[0], data[1]) / QUAT_LSB;
  float qx = combineInt16(data[2], data[3]) / QUAT_LSB;
  float qy = combineInt16(data[4], data[5]) / QUAT_LSB;
  float qz = combineInt16(data[6], data[7]) / QUAT_LSB;

  if (!bnoRead(REG_LIN_ACCEL, data, 6)) return false;
  float ax = combineInt16(data[0], data[1]) / ACCEL_LSB_PER_MS2;
  float ay = combineInt16(data[2], data[3]) / ACCEL_LSB_PER_MS2;
  float az = combineInt16(data[4], data[5]) / ACCEL_LSB_PER_MS2;

  if (!bnoRead(REG_GYRO, data, 6)) return false;
  float gx = combineInt16(data[0], data[1]) / GYRO_LSB_PER_DPS;
  float gy = combineInt16(data[2], data[3]) / GYRO_LSB_PER_DPS;
  float gz = combineInt16(data[4], data[5]) / GYRO_LSB_PER_DPS;

  float acc[3] = {ax, ay, az};
  removeBias(acc, sqrtf(gx * gx + gy * gy + gz * gz));
  ax = acc[0];
  ay = acc[1];
  az = acc[2];

  if (!bnoRead(REG_CALIB_STAT, &calib, 1)) return false;

  Serial.printf(
    "{\"t\":%lu,\"qw\":%.4f,\"qx\":%.4f,\"qy\":%.4f,\"qz\":%.4f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"cal\":[%d,%d,%d,%d]}\n",
    millis(), qw, qx, qy, qz, ax, ay, az,
    (calib >> 6) & 3, (calib >> 4) & 3, (calib >> 2) & 3, calib & 3
  );
  return true;
}

/**
 * @brief Learns the accel bias while still and removes it
 *
 * @param acc Linear accel [x, y, z], corrected in place
 * @param rate Gyro magnitude in deg/s
 */
void removeBias(float acc[3], float rate) {
  static float bias[3] = {0};
  static float last[3] = {0};
  static uint8_t stillCount = 0;

  bool still = rate < STILL_GYRO_DPS;
  for (int i = 0; i < 3; i++) {
    still = still && fabsf(acc[i] - last[i]) < STILL_ACCEL_STEP && fabsf(acc[i]) < MAX_BIAS;
    last[i] = acc[i];
  }

  if (!still) stillCount = 0;
  else if (stillCount < STILL_SAMPLES) stillCount++;

  for (int i = 0; i < 3; i++) {
    if (stillCount >= STILL_SAMPLES) bias[i] += BIAS_ALPHA * (acc[i] - bias[i]);
    acc[i] -= bias[i];
  }
}

/**
 * @brief Initializes the ESP32 and BNO055 communication
 *
 * @note Sets lastInitAttemptMs after the initial initialization attempt
 *       so subsequent retries respect INIT_RETRY_MS
 */
void setup() {
  Serial.begin(115200);

  // Initialize status LED
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  // Initialize UART communication with the BNO055
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);

  // Wait for the serial monitor
  delay(SERIAL_STARTUP_MS);

  Serial.println("\n> Serial Monitor Active");

  // Reset and initialize the BNO055
  resetBNO055();
  imuReady = initializeBNO055();
  lastInitAttemptMs = millis();

  // Reboot the ESP32 in case loop() stalls
  enableLoopWDT();
}

/**
 * @brief Handles LED updates, BNO055 recovery, and sensor reading
 *
 * @note Sensor reset, initialization, and UART timeouts block the loop
 */
void loop() {
  // Update status LED
  if (millis() - lastBlinkMs >= BLINK_PERIOD_MS) {
    lastBlinkMs = millis();

    ledState = !ledState;
    digitalWrite(PIN_LED, ledState);
  }

  // Reset and retry if the BNO055 is unavailable
  if (!imuReady && millis() - lastInitAttemptMs >= INIT_RETRY_MS) {
    lastInitAttemptMs = millis();

    Serial.println("\n> BNO055 Unavailable");
    resetBNO055();
    imuReady = initializeBNO055();
    failCount = 0;
  }

  if (imuReady && millis() - lastReadMs >= SENSOR_READ_MS) {
    lastReadMs = millis();

    // Sneakily reset into CONFIG mode?
    if (millis() - lastModeCheckMs >= MODE_CHECK_MS) {
      lastModeCheckMs = millis();

      uint8_t mode = 0;

      if (bnoRead(REG_OPR_MODE, &mode, 1) && mode != MODE_NDOF) {
        imuReady = false;
        return;
      }
    }

    // Consecutive failures implicate a disconnect
    if (readSensorData()) {
      failCount = 0;
    } else if (++failCount >= MAX_FAILS) {
      imuReady = false;
    }
  }
}