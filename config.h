// constants, constants, constants
// kept here so they don't clog up the main sketch

#pragma once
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
constexpr unsigned long SENSOR_READ_MS    = 15;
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
constexpr uint8_t REG_GYRO       = 0x14;  // x, y, z
constexpr uint8_t REG_ACCEL      = 0x08;  // x, y, z
constexpr uint8_t REG_LIN_ACCEL  = 0x28;  // x, y, z
constexpr uint8_t REG_QUAT       = 0x20;  // w, x, y, z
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
constexpr uint8_t UNITS_DEFAULT = 0x00;  // m/s^2

// Sensor scale factors
constexpr float QUAT_LSB          = 16384.0f;
constexpr float ACCEL_LSB_PER_MS2 = 100.0f;
constexpr float GYRO_LSB_PER_DPS  = 16.0f;

// BNO055 hardware reset
constexpr uint8_t  PIN_BNO_RST        = 4;
constexpr uint32_t BNO_RESET_PULSE_MS = 10;
constexpr uint32_t BNO_BOOT_MS        = 800;

// Fault detection
constexpr uint32_t MODE_CHECK_MS = 1000;
constexpr uint8_t  MAX_FAILS     = 5;  // before reset

// Bias tracking
constexpr float   STILL_GYRO_DPS   = 1.0f;
constexpr float   STILL_ACCEL_STEP = 0.1f;
constexpr float   MAX_BIAS         = 0.5f;
constexpr float   BIAS_ALPHA       = 0.02f;
constexpr uint8_t STILL_SAMPLES    = 50;