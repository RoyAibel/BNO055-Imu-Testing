#include <Arduino.h>

#define IMU_RX 18
#define IMU_TX 17
#define LED_PIN 3

// BNO055 registers
#define CHIP_ID_REG     0x00
#define PAGE_ID_REG     0x07
#define ACCEL_REG       0x08
#define EULER_REG       0x1A
#define CALIB_REG       0x35
#define UNIT_SEL_REG    0x3B
#define OPR_MODE_REG    0x3D
#define PWR_MODE_REG    0x3E
#define SYS_STATUS_REG  0x39
#define SYS_ERR_REG     0x3A

#define CONFIG_MODE 0x00
#define NDOF_MODE   0x0C

unsigned long lastBlink = 0;
unsigned long lastRead = 0;
unsigned long lastInitAttempt = 0;

bool ledState = false;
bool imuReady = false;

// ----------------------------------
// BNO055 UART READ
// ----------------------------------
bool bnoRead(uint8_t reg, uint8_t *data, uint8_t len) {

  while (Serial1.available()) Serial1.read();

  uint8_t cmd[] = {0xAA, 0x01, reg, len};

  Serial1.write(cmd, sizeof(cmd));
  Serial1.flush();

  unsigned long start = millis();

  while (Serial1.available() < 2) {
    if (millis() - start > 300) {
      Serial.printf("READ 0x%02X: TIMEOUT\n", reg);
      return false;
    }
    delay(1);
  }

  uint8_t header = Serial1.read();
  uint8_t count = Serial1.read();

  if (header == 0xEE) {
    Serial.printf(
      "READ 0x%02X: ERROR 0x%02X\n",
      reg, count
    );
    return false;
  }

  if (header != 0xBB || count != len) {
    Serial.printf(
      "READ 0x%02X: INVALID RESPONSE %02X %02X\n",
      reg, header, count
    );
    return false;
  }

  for (int i = 0; i < len; i++) {
    while (!Serial1.available()) {
      if (millis() - start > 300) {
        Serial.printf("READ 0x%02X: DATA TIMEOUT\n", reg);
        return false;
      }
      delay(1);
    }

    data[i] = Serial1.read();
  }

  return true;
}

// ----------------------------------
// BNO055 UART WRITE
// ----------------------------------
bool bnoWrite(uint8_t reg, uint8_t value) {

  while (Serial1.available()) Serial1.read();

  uint8_t cmd[] = {
    0xAA, 0x00, reg, 0x01, value
  };

  Serial1.write(cmd, sizeof(cmd));
  Serial1.flush();

  unsigned long start = millis();

  while (Serial1.available() < 2) {
    if (millis() - start > 300) {
      Serial.printf("WRITE 0x%02X: TIMEOUT\n", reg);
      return false;
    }
    delay(1);
  }

  uint8_t header = Serial1.read();
  uint8_t status = Serial1.read();

  if (header == 0xEE && status == 0x01) {
    Serial.printf(
      "WRITE 0x%02X = 0x%02X: OK\n",
      reg, value
    );
    return true;
  }

  Serial.printf(
    "WRITE 0x%02X = 0x%02X: FAILED (%02X %02X)\n",
    reg, value, header, status
  );

  return false;
}

// ----------------------------------
// READ REGISTER AND PRINT VALUE
// ----------------------------------
bool printRegister(const char *name, uint8_t reg) {

  uint8_t value = 0;

  if (!bnoRead(reg, &value, 1)) {
    Serial.printf("%s: READ FAILED\n", name);
    return false;
  }

  Serial.printf("%s: 0x%02X\n", name, value);
  return true;
}

// ----------------------------------
// INITIALIZE BNO055
// ----------------------------------
bool initializeBNO055() {

  Serial.println();
  Serial.println("========== INITIALIZATION ==========");

  uint8_t chipID = 0;

  if (!bnoRead(CHIP_ID_REG, &chipID, 1)) {
    Serial.println("FAILED: CHIP_ID communication");
    return false;
  }

  Serial.printf("CHIP_ID = 0x%02X\n", chipID);

  if (chipID != 0xA0) {
    Serial.println("FAILED: Invalid chip ID");
    return false;
  }

  // Enter CONFIG mode
  Serial.println("Entering CONFIG mode...");

  if (!bnoWrite(OPR_MODE_REG, CONFIG_MODE)) {
    Serial.println("FAILED: CONFIG mode write");
    return false;
  }

  delay(30);

  printRegister("OPR_MODE after CONFIG", OPR_MODE_REG);

  // Select page 0
  if (!bnoWrite(PAGE_ID_REG, 0x00)) {
    Serial.println("FAILED: PAGE_ID write");
    return false;
  }

  // Normal power mode
  if (!bnoWrite(PWR_MODE_REG, 0x00)) {
    Serial.println("FAILED: PWR_MODE write");
    return false;
  }

  delay(20);

  // Default units
  if (!bnoWrite(UNIT_SEL_REG, 0x00)) {
    Serial.println("FAILED: UNIT_SEL write");
    return false;
  }

  // Enable NDOF mode
  Serial.println("Entering NDOF mode...");

  if (!bnoWrite(OPR_MODE_REG, NDOF_MODE)) {
    Serial.println("FAILED: NDOF mode write");
    return false;
  }

  delay(100);

  uint8_t mode = 0;

  if (!bnoRead(OPR_MODE_REG, &mode, 1)) {
    Serial.println("FAILED: Cannot verify NDOF mode");
    return false;
  }

  Serial.printf("OPR_MODE after NDOF = 0x%02X\n", mode);

  if (mode != NDOF_MODE) {
    Serial.println("FAILED: Sensor did not enter NDOF");
    return false;
  }

  Serial.println("SUCCESS: BNO055 initialized!");
  return true;
}

// ----------------------------------
// CONVERT LITTLE-ENDIAN INT16
// ----------------------------------
int16_t getInt16(uint8_t lsb, uint8_t msb) {
  return (int16_t)(
    (uint16_t)lsb | ((uint16_t)msb << 8)
  );
}

// ----------------------------------
// READ SENSOR DATA
// ----------------------------------
void readSensorData() {

  uint8_t data[6];

  Serial.println();
  Serial.println("========== SENSOR DATA ==========");

  // Euler angles
  if (bnoRead(EULER_REG, data, 6)) {

    float heading = getInt16(data[0], data[1]) / 16.0f;
    float roll    = getInt16(data[2], data[3]) / 16.0f;
    float pitch   = getInt16(data[4], data[5]) / 16.0f;

    Serial.printf(
      "Heading: %.2f | Roll: %.2f | Pitch: %.2f deg\n",
      heading, roll, pitch
    );
  }

  // Accelerometer
  if (bnoRead(ACCEL_REG, data, 6)) {

    float ax = getInt16(data[0], data[1]) / 100.0f;
    float ay = getInt16(data[2], data[3]) / 100.0f;
    float az = getInt16(data[4], data[5]) / 100.0f;

    Serial.printf(
      "Accel X: %.2f | Y: %.2f | Z: %.2f m/s^2\n",
      ax, ay, az
    );
  }

  // Calibration
  uint8_t calib = 0;

  if (bnoRead(CALIB_REG, &calib, 1)) {

    Serial.printf(
      "Calibration SYS=%d GYR=%d ACC=%d MAG=%d\n",
      (calib >> 6) & 3,
      (calib >> 4) & 3,
      (calib >> 2) & 3,
      calib & 3
    );
  }

  printRegister("SYS_STATUS", SYS_STATUS_REG);
  printRegister("SYS_ERROR", SYS_ERR_REG);
}

// ----------------------------------
// SETUP
// ----------------------------------
void setup() {

  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial1.begin(115200, SERIAL_8N1, IMU_RX, IMU_TX);

  delay(1500);

  Serial.println();
  Serial.println("ESP32-S3 BNO055 UART DIAGNOSTICS");

  imuReady = initializeBNO055();
}

// ----------------------------------
// LOOP
// ----------------------------------
void loop() {

  // Blink LED
  if (millis() - lastBlink >= 500) {

    lastBlink = millis();

    ledState = !ledState;
    digitalWrite(LED_PIN, ledState);
  }

  // Retry initialization every 5 seconds
  if (!imuReady && millis() - lastInitAttempt >= 5000) {

    lastInitAttempt = millis();

    Serial.println("Retrying BNO055 initialization...");
    imuReady = initializeBNO055();
  }

  // Read sensor once per second
  if (imuReady && millis() - lastRead >= 1000) {

    lastRead = millis();
    readSensorData();
  }
}
