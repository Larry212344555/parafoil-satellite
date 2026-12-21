#pragma once
#include <Arduino.h>

namespace Config {

  constexpr bool DEBUG = true;

  // Target & Loop Timing
  constexpr double   TARGET_LAT          = 0.0;
  constexpr double   TARGET_LONG         = 0.0;
  constexpr float    TARGET_ALT          = 0.0f;
  constexpr uint32_t PID_PERIOD_MS       = 20;
  constexpr uint32_t DEPLOYMENT_DELAY_MS = 3500;

  // GPS
  constexpr uint32_t GPS_FREQ            = 5;
  constexpr uint32_t GPS_BAUD_INIT       = 9600;
  constexpr uint32_t GPS_BAUD_FAST       = 38400;
  constexpr int      GPS_RX_PIN          = 33;
  constexpr int      GPS_TX_PIN          = 32;
  constexpr uint32_t GPS_TIMEOUT_MS      = 1000;
  constexpr float    GPS_MIN_SPEED_MPS   = 1.5f;

  // IMU
  constexpr int      IMU_CS              = 27;
  constexpr int      IMU_INT             = 26;
  constexpr int      IMU_RESET           = 25;
  constexpr uint32_t IMU_PERIOD_US       = 20000;
  constexpr uint32_t IMU_TIMEOUT_MS      = 250;
  constexpr float    IMU_YAW_SIGN        = -1.0f;

  // BMP388
  constexpr uint8_t  BMP_SCL             = 22;
  constexpr uint8_t  BMP_SDA             = 21;
  constexpr uint8_t  BMP_I2C_ADDR        = 0x77;
  constexpr uint32_t BARO_PERIOD_MS      = 40;
  constexpr float    BARO_MIN_PA         = 25000.0f;
  constexpr float    BARO_MAX_PA         = 110000.0f;
  constexpr float    BARO_ALT_ALPHA      = 0.25f;
  constexpr float    BARO_VEL_ALPHA      = 0.20f;

  // Navigation
  constexpr float    YAW_OFFSET_ALPHA       = 0.02f;
  constexpr uint32_t IMU_FALLBACK_MAX_MS    = 15000;
  constexpr float    FALL_SINK_THRESH_MPS   = -1.5f;
  constexpr uint32_t FALL_CONFIRM_MS        = 1000;
  constexpr float    SPIRAL_SINK_THRESH_MPS = -5.5f;
  constexpr float    SPIRAL_YAW_RATE_DPS    = 120.0f;
  constexpr uint32_t SPIRAL_HOLD_MS         = 1500;
  constexpr float    LANDED_VZ_THRESH_MPS   = 0.3f;
  constexpr float    LANDED_SPD_THRESH_MPS  = 0.5f;
  constexpr uint32_t LANDED_CONFIRM_MS      = 3000;

  // Control
  constexpr float    Kp                  = 0.015f;
  constexpr float    Ki                  = 0.0f;
  constexpr float    Kd                  = 0.005f;
  constexpr float    I_LIMIT             = 0.2f;
  constexpr float    STEERING_DEADBAND   = 0.05f;
  constexpr float    SLACK               = 0.0f;
  constexpr float    MAX_PULL_PER_SEC    = 1.5f;
  constexpr int      STEERING_DIR        = -1;

  // Servo
  constexpr int      SERVO_RX_PIN         = 16;
  constexpr int      SERVO_TX_PIN         = 17;
  constexpr uint32_t SERVO_BAUD           = 1000000;
  constexpr uint8_t  SERVO_ID             = 1;
  constexpr int      SERVO_NEUTRAL        = 2048;
  constexpr int      SERVO_MAX_DEFLECTION = 1000;
  constexpr int      CENTER_TOLERANCE     = 30;
  constexpr uint32_t HEALTH_PERIOD_MS     = 200;
  constexpr uint32_t CENTER_TIMEOUT_MS    = 4000;
  constexpr uint16_t CENTER_SPEED         = 400;
  constexpr uint8_t  CENTER_ACC           = 20;
  constexpr uint32_t SERVO_IO_TIMEOUT_MS  = 15;

}
