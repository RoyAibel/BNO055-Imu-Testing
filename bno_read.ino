// ESP32-S3 WROOM-1
// BNO055 communication over UART

#include <Arduino.h>

// UART pins
constexpr uint8_t PIN_RX = 18;
constexpr uint8_t PIN_TX = 17;

// Status LED
constexpr uint8_t PIN_LED = 3;

// Timing configuration
constexpr unsigned long INIT_RETRY_MS     = 5000;
constexpr unsigned long UART_TIMEOUT_MS   = 300;
constexpr unsigned long BLINK_PERIOD_MS   = 500;
constexpr unsigned long SENSOR_READ_MS    = 1000;
constexpr unsigned long SERIAL_STARTUP_MS = 1500;

// BNO055 mode switch delays
constexpr unsigned long CONFIG_SWITCH_MS = 30;
constexpr unsigned long POWER_MODE_MS    = 20;
constexpr unsigned long NDOF_SWITCH_MS   = 100;

// BNO055 UART protocol bytes
constexpr uint8_t UART_START_BYTE  = 0xAA;
constexpr uint8_t UART_CMD_WRITE   = 0x00;
constexpr uint8_t UART_CMD_READ    = 0x01;
constexpr uint8_t UART_RESP_READ   = 0xBB;
constexpr uint8_t UART_RESP_STATUS = 0xEE;
constexpr uint8_t UART_STATUS_OK   = 0x01;

// BNO055 identification
constexpr uint8_t BNO055_CHIP_ID = 0xA0;

// BNO055 configuration registers
constexpr uint8_t REG_CHIP_ID  = 0x00;
constexpr uint8_t REG_PAGE_ID  = 0x07;
constexpr uint8_t REG_UNIT_SEL = 0x3B;
constexpr uint8_t REG_OPR_MODE = 0x3D;
constexpr uint8_t REG_PWR_MODE = 0x3E;

// BNO055 data registers
constexpr uint8_t REG_ACCEL      = 0x08;  // x, y, z
constexpr uint8_t REG_EULER      = 0x1A;  // yaw, roll, pitch
constexpr uint8_t REG_CALIB_STAT = 0x35;  // sys, gyr, acc, mag

// BNO055 status registers
constexpr uint8_t REG_SYS_STATUS = 0x39;
constexpr uint8_t REG_SYS_ERROR  = 0x3A;

// BNO055 operating modes
constexpr uint8_t MODE_CONFIG = 0x00;
constexpr uint8_t MODE_NDOF   = 0x0C;

// BNO055 register values
constexpr uint8_t PAGE_0        = 0x00;
constexpr uint8_t PWR_NORMAL    = 0x00;
constexpr uint8_t UNITS_DEFAULT = 0x00;

// Sensor scale factors
constexpr float EULER_LSB_PER_DEG = 16.0f;
constexpr float ACCEL_LSB_PER_MS2 = 100.0f;

// Timing state
unsigned long lastBlinkMs       = 0;
unsigned long lastReadMs        = 0;
unsigned long lastInitAttemptMs = 0;

// Status state
bool ledState = false;
bool imuReady = false;

/**
 * @brief Reads a specified register from the BNO055 over UART
 *
 * Sends a register read command and waits for the sensor's response.
 * The response is validated before its payload is copied into the
 * provided data buffer.
 *
 * Command format:
 *   [0xAA] [0x01] [register] [length]
 *
 * Expected response formats:
 *   Success: [0xBB] [length] [data...]
 *   Error:   [0xEE] [error_code]
 *
 * @param reg    Register address to read
 * @param data   Buffer where the received data is stored.
 *               Must have enough space to hold `len` bytes.
 * @param len    Number of bytes to read
 *
 * @return true  If the response is valid and all requested bytes are read
 * @return false If the sensor reports an error, the response is invalid,
 *               or a timeout occurs
 *
 * @note Uses Serial1 for communication with the sensor
 * @note Discards previously buffered UART data before transmitting
 * @note Unexpected trailing response data is discarded on the next transaction
 * @note Aborts the transaction if it exceeds UART_TIMEOUT_MS
 */
bool bnoRead(uint8_t reg, uint8_t* data, uint8_t len) {
  // Discard stale bytes from earlier transactions
  while (Serial1.available()) Serial1.read();

  // Send register read command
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
 * @brief Writes a single byte to a specified BNO055 register over UART
 *
 * Sends a register write command and waits for the sensor's response.
 * The response is validated to determine whether the write was successful.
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
 * @return true  If the sensor acknowledges the write
 * @return false If the response is invalid or a timeout occurs
 *
 * @note Uses Serial1 for communication with the sensor
 * @note Discards previously buffered UART data before transmitting
 * @note Aborts the transaction if it exceeds UART_TIMEOUT_MS
 */
bool bnoWrite(uint8_t reg, uint8_t value) {
  // Discard stale bytes from earlier transactions
  while (Serial1.available()) Serial1.read();

  // Send register write command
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

  // Report an unexpected response
  Serial.printf("\t\t\tWrite 0x%02X = 0x%02X: FAIL (%02X %02X)\n",
                reg, value, header, status);

  return false;
}

/**
 * @brief Reads and prints a single BNO055 register over UART
 *
 * Uses bnoRead() to retrieve one byte from the specified register.
 * The register value is printed in hexadecimal if the read succeeds.
 *
 * @param name Label used to identify the register in the serial output
 * @param reg  Register address to read
 *
 * @return true  If the register is read successfully and its value is printed
 * @return false If the register read fails
 *
 * @note Uses bnoRead() for communication with the sensor
 * @note Prints an error message if the register cannot be read
 */
bool printRegister(const char* name, uint8_t reg) {
  uint8_t value = 0;

  // Read the register
  if (!bnoRead(reg, &value, 1)) {
    Serial.printf("\t\t%s: Read Failed\n", name);
    return false;
  }

  // Print the register value
  Serial.printf("\t\t%s: 0x%02X\n", name, value);
  return true;
}

/**
 * @brief Initializes the BNO055 sensor
 *
 * Verifies sensor communication and identification before configuring
 * its power mode, measurement units, and operating mode.
 *
 * Initialization sequence:
 *   - Verify CHIP_ID
 *   - Enter CONFIG mode
 *   - Select register page 0
 *   - Configure normal power mode
 *   - Configure measurement units
 *   - Enter NDOF mode
 *   - Verify the selected operating mode
 *
 * @return true  If the sensor is successfully initialized
 * @return false If communication fails or configuration is unsuccessful
 *
 * @note Requires UART communication to be initialized beforehand
 * @note Uses CONFIG mode for register configuration
 */
bool initializeBNO055() {
  Serial.println("\n> Initializing IMU Connection");

  uint8_t chipId = 0;

  // Verify sensor identification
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

  // Enter CONFIG mode
  Serial.println("\tEntering CONFIG mode");

  if (!bnoWrite(REG_OPR_MODE, MODE_CONFIG)) {
    Serial.println("\t\tFailed: CONFIG mode write");
    return false;
  }

  delay(CONFIG_SWITCH_MS);

  if (!printRegister("OPR_MODE after CONFIG", REG_OPR_MODE)) {
    return false;
  }

  // Select register page 0
  Serial.println("\tSelecting register page 0");

  if (!bnoWrite(REG_PAGE_ID, PAGE_0)) {
    Serial.println("\t\tFailed: PAGE_ID write");
    return false;
  }

  // Configure normal power mode
  Serial.println("\tConfiguring power mode");

  if (!bnoWrite(REG_PWR_MODE, PWR_NORMAL)) {
    Serial.println("\t\tFailed: PWR_MODE write");
    return false;
  }

  delay(POWER_MODE_MS);

  // Configure measurement units
  Serial.println("\tConfiguring measurement units");

  if (!bnoWrite(REG_UNIT_SEL, UNITS_DEFAULT)) {
    Serial.println("\t\tFailed: UNIT_SEL write");
    return false;
  }

  // Enter NDOF mode
  Serial.println("\tEntering NDOF mode");

  if (!bnoWrite(REG_OPR_MODE, MODE_NDOF)) {
    Serial.println("\t\tFailed: NDOF mode write");
    return false;
  }

  delay(NDOF_SWITCH_MS);

  // Verify operating mode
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
 * @brief Combines two BNO055 register bytes into a signed 16-bit value
 *
 * The BNO055 stores each 16-bit measurement as two registers with the
 * least significant byte at the lower address.
 *
 * @param lsb Byte from the lower register address
 * @param msb Byte from the higher register address
 *
 * @return Signed 16-bit value built from both bytes
 */
int16_t combineInt16(uint8_t lsb, uint8_t msb) {
  return (int16_t)(
    (uint16_t)lsb | ((uint16_t)msb << 8)
  );
}

/**
 * @brief Reads and prints orientation, acceleration, and status data
 *
 * Reads the Euler angles, accelerometer, and calibration registers, then
 * prints the converted values followed by the system status and error
 * registers. A failed read skips that section of the output.
 *
 * Euler register order:  [yaw] [roll] [pitch], 2 bytes each
 * Accelerometer order:   [x] [y] [z], 2 bytes each
 * Calibration byte:      [SYS:2] [GYR:2] [ACC:2] [MAG:2], 3 is fully calibrated
 *
 * @note Uses bnoRead() for communication with the sensor
 * @note Euler angles are in degrees and acceleration is in m/s^2
 */
void readSensorData() {
  uint8_t data[6];

  Serial.println("\n> Sensor Data");

  // Read Euler angles
  if (bnoRead(REG_EULER, data, 6)) {
    float yaw   = combineInt16(data[0], data[1]) / EULER_LSB_PER_DEG;
    float roll  = combineInt16(data[2], data[3]) / EULER_LSB_PER_DEG;
    float pitch = combineInt16(data[4], data[5]) / EULER_LSB_PER_DEG;

    Serial.printf("\tPitch: %.2f, Yaw: %.2f, Roll: %.2f\n", pitch, yaw, roll);
  }

  // Read accelerometer
  if (bnoRead(REG_ACCEL, data, 6)) {
    float accelX = combineInt16(data[0], data[1]) / ACCEL_LSB_PER_MS2;
    float accelY = combineInt16(data[2], data[3]) / ACCEL_LSB_PER_MS2;
    float accelZ = combineInt16(data[4], data[5]) / ACCEL_LSB_PER_MS2;

    Serial.printf("\tAccel = %.2fi + %.2fj + %.2fk m/s^2\n",
                  accelX, accelY, accelZ);
  }

  // Read calibration status
  uint8_t calib = 0;

  if (bnoRead(REG_CALIB_STAT, &calib, 1)) {
    Serial.printf(
      "\tCalibration: SYS=%d GYR=%d ACC=%d MAG=%d\n",
      (calib >> 6) & 3,
      (calib >> 4) & 3,
      (calib >> 2) & 3,
      calib & 3
    );
  }

  // Print system status and error codes
  printRegister("SYS_STATUS", REG_SYS_STATUS);
  printRegister("SYS_ERROR", REG_SYS_ERROR);
}

/**
 * @brief Initializes the ESP32 and BNO055 communication
 *
 * Configures the status LED, starts the USB serial monitor and UART
 * connection to the BNO055, then attempts sensor initialization.
 *
 * @note Sets lastInitAttemptMs after the initial initialization attempt
 *       so subsequent retries respect INIT_RETRY_MS
 */
void setup() {
  // Initialize serial monitor
  Serial.begin(115200);

  // Initialize status LED
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  // Initialize UART communication with the BNO055
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);

  // Wait for the serial monitor to connect
  delay(SERIAL_STARTUP_MS);

  Serial.println("\n> Serial Monitor Active");

  // Initialize the BNO055
  imuReady = initializeBNO055();
  lastInitAttemptMs = millis();
}

/**
 * @brief Handles LED updates, BNO055 reconnection, and sensor reading
 *
 * Blinks the status LED at BLINK_PERIOD_MS intervals, retries sensor
 * initialization every INIT_RETRY_MS while the BNO055 is unavailable,
 * and reads sensor data every SENSOR_READ_MS once it is ready.
 *
 * @note Uses millis() for non-blocking timing
 */
void loop() {
  // Update status LED
  if (millis() - lastBlinkMs >= BLINK_PERIOD_MS) {
    lastBlinkMs = millis();

    ledState = !ledState;
    digitalWrite(PIN_LED, ledState);
  }

  // Retry BNO055 initialization if disconnected
  if (!imuReady && millis() - lastInitAttemptMs >= INIT_RETRY_MS) {
    lastInitAttemptMs = millis();

    Serial.println("\n> BNO055 Disconnected");
    imuReady = initializeBNO055();
  }

  // Read sensor data at fixed intervals
  if (imuReady && millis() - lastReadMs >= SENSOR_READ_MS) {
    lastReadMs = millis();
    readSensorData();
  }
}
