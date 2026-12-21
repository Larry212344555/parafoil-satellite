#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_BMP3XX.h>
#include "Config.hpp"

struct EulerAngles {
  float yaw   = 0.0f;
  float pitch = 0.0f;
  float roll  = 0.0f;
};

struct Sensors {
  // BMP388
  Adafruit_BMP3XX bmp;
  bool     baro_ok            = false;
  uint8_t  baro_fail_count    = 0;
  uint32_t last_baro_ms       = 0;
  float    ground_pressure_pa = 101325.0f;
  float    drop_pressure_pa   = 101325.0f;
  bool     drop_latched       = false;
  float    pressure_pa        = 0.0f;
  float    temperature_c      = 0.0f;
  float    alt_agl_m          = 0.0f;
  float    alt_from_drop_m    = 0.0f;
  float    vertical_speed_mps = 0.0f;

  // BNO085
  Adafruit_BNO08x   imu{Config::IMU_RESET};
  sh2_SensorValue_t sensorValue;
  EulerAngles       euler;
  bool     imu_on             = false;
  bool     imu_data           = false;
  bool     imu_err_printed    = false;
  uint32_t last_imu_ms        = 0;
  float    current_yaw        = 0.0f;
  float    current_yaw_rate   = 0.0f;
  int      accuracy           = 0;

  // GPS
  SFE_UBLOX_GNSS gps;
  bool     gps_connected      = false;
  bool     gps_signal         = false;
  bool     gps_good           = false;
  uint32_t last_gps_signal    = 0;
  double   current_lat        = 0.0;
  double   current_long       = 0.0;
  float    current_speed      = 0.0f;
  float    current_gps        = 0.0f;

  void init_gps(HardwareSerial &port) {
    if (Config::DEBUG) {
      gps.enableDebugging();
    }

    port.begin(Config::GPS_BAUD_FAST, SERIAL_8N1, Config::GPS_RX_PIN, Config::GPS_TX_PIN);
    gps_connected = gps.begin(port);

    if (!gps_connected) {
      port.updateBaudRate(Config::GPS_BAUD_INIT);
      if (gps.begin(port)) {
        gps.setSerialRate(Config::GPS_BAUD_FAST);
        delay(100);
        port.updateBaudRate(Config::GPS_BAUD_FAST);
        gps_connected = gps.begin(port);
      }
    }

    if (gps_connected) {
      gps.setUART1Output(COM_TYPE_UBX);
      gps.setDynamicalModel(DYN_MODEL_AIRBORNE1g);
      gps.setNavigationFrequency(Config::GPS_FREQ);
      gps.setAutoPVT(true);
      if (Config::DEBUG) {
        Serial.println("[GPS] Connected and configured (UBX @ 5 Hz)");
      }
    } else if (Config::DEBUG) {
      Serial.println("[GPS] ERROR: Module not detected on UART");
    }
  }

  void update_GPS() {
    if (!gps_connected) return;

    if (gps.getPVT()) {
      bool valid_fix = gps.getGnssFixOk() &&
                       !gps.getInvalidLlh() &&
                       (gps.getFixType() >= 3);

      if (valid_fix) {
        last_gps_signal = millis();
        gps_signal      = true;
        current_long    = gps.getLongitude() * 1e-7;
        current_lat     = gps.getLatitude()  * 1e-7;
        current_speed   = gps.getGroundSpeed() / 1000.0f;
        current_gps     = gps.getHeading() * 1e-5f;
      } else {
        gps_signal = false;
      }
    }

    if (gps_signal && (millis() - last_gps_signal > Config::GPS_TIMEOUT_MS)) {
      gps_signal = false;
    }

    gps_good = gps_signal && (current_speed > Config::GPS_MIN_SPEED_MPS);
  }

  void init_IMU() {
    imu_on = imu.begin_SPI(Config::IMU_CS, Config::IMU_INT, &SPI);

    if (imu_on) {
      enableIMU();
    }

    if (Config::DEBUG) {
      Serial.printf("[IMU] Online: %s | Reports enabled: %s\n",
                    imu_on ? "true" : "false",
                    imu_data ? "true" : "false");
    }
  }

  void enableIMU() {
    bool gyro_ok = imu.enableReport(SH2_GYROSCOPE_CALIBRATED, Config::IMU_PERIOD_US);
    bool rv_ok   = imu.enableReport(SH2_GAME_ROTATION_VECTOR, Config::IMU_PERIOD_US);
    imu_data     = gyro_ok && rv_ok;
    if (imu_data) {
      imu_err_printed = false;
    }
  }

  static void quaternionToEuler(float qr, float qi, float qj, float qk,
                                EulerAngles *ypr, bool degrees) {
    float sqr = qr * qr;
    float sqi = qi * qi;
    float sqj = qj * qj;
    float sqk = qk * qk;

    float sinp = -2.0f * (qi * qk - qj * qr) / (sqi + sqj + sqk + sqr);
    sinp = constrain(sinp, -1.0f, 1.0f);

    ypr->yaw   = atan2f(2.0f * (qi * qj + qk * qr), (sqi - sqj - sqk + sqr));
    ypr->pitch = asinf(sinp);
    ypr->roll  = atan2f(2.0f * (qj * qk + qi * qr), (-sqi - sqj + sqk + sqr));

    if (degrees) {
      ypr->yaw   *= RAD_TO_DEG;
      ypr->pitch *= RAD_TO_DEG;
      ypr->roll  *= RAD_TO_DEG;
    }
  }

  void update_IMU() {
    if (!imu_on) return;

    if (imu.wasReset()) {
      enableIMU();
    }

    if (imu_data) {
      int samples = 0;
      while (samples < 4 && imu.getSensorEvent(&sensorValue)) {
        samples++;
        last_imu_ms = millis();

        switch (sensorValue.sensorId) {
          case SH2_GAME_ROTATION_VECTOR: {
            const auto &rv = sensorValue.un.gameRotationVector;
            quaternionToEuler(rv.real, rv.i, rv.j, rv.k, &euler, true);
            current_yaw = Config::IMU_YAW_SIGN * euler.yaw;
            accuracy    = sensorValue.status;
            break;
          }
          case SH2_GYROSCOPE_CALIBRATED: {
            current_yaw_rate = Config::IMU_YAW_SIGN * sensorValue.un.gyroscope.z * RAD_TO_DEG;
            break;
          }
        }
      }
    } else if (Config::DEBUG && !imu_err_printed) {
      Serial.println("[IMU] ERROR: Reports not enabled / no data");
      imu_err_printed = true;
    }
  }

  static float pressure_to_rel_alt_m(float live_pa, float ref_pa) {
    return 44330.0f * (1.0f - powf(live_pa / ref_pa, 0.190295f));
  }

  void init_BMP388() {
    if (!bmp.begin_I2C(Config::BMP_I2C_ADDR, &Wire)) {
      baro_ok = false;
      if (Config::DEBUG) {
        Serial.println("[BMP388] ERROR: Sensor not found on I2C");
      }
      return;
    }

    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_25_HZ);

    for (int i = 0; i < 10; i++) {
      bmp.performReading();
      delay(45);
    }

    double sum_pa = 0.0;
    int valid_samples = 0;

    for (int i = 0; i < 40 && valid_samples < 30; i++) {
      if (bmp.performReading()) {
        float p = bmp.pressure;
        if (!isnan(p) && p >= Config::BARO_MIN_PA && p <= Config::BARO_MAX_PA) {
          sum_pa += p;
          valid_samples++;
        }
      }
      delay(45);
    }

    if (valid_samples >= 20) {
      ground_pressure_pa = (float)(sum_pa / valid_samples);
      drop_pressure_pa   = ground_pressure_pa;
      pressure_pa        = ground_pressure_pa;
      alt_agl_m          = 0.0f;
      alt_from_drop_m    = 0.0f;
      vertical_speed_mps = 0.0f;
      baro_ok            = true;
      baro_fail_count    = 0;
      last_baro_ms       = millis();

      if (Config::DEBUG) {
        Serial.printf("[BMP388] Ready. Ground baseline: %.2f Pa\n", ground_pressure_pa);
      }
    } else {
      baro_ok = false;
      if (Config::DEBUG) {
        Serial.printf("[BMP388] ERROR: Invalid pressure during boot (last=%.2f Pa)\n", bmp.pressure);
      }
    }
  }

  void latch_drop_reference() {
    if (baro_ok && pressure_pa >= Config::BARO_MIN_PA && pressure_pa <= Config::BARO_MAX_PA) {
      drop_pressure_pa = pressure_pa;
      drop_latched     = true;
      alt_from_drop_m  = 0.0f;
    }
  }

  void update_BMP388() {
    uint32_t now = millis();
    if (now - last_baro_ms < Config::BARO_PERIOD_MS) return;

    float dt_s   = (now - last_baro_ms) / 1000.0f;
    last_baro_ms = now;

    if (!bmp.performReading()) {
      handle_baro_failure();
      return;
    }

    float raw_pa = bmp.pressure;

    if (isnan(raw_pa) || raw_pa < Config::BARO_MIN_PA || raw_pa > Config::BARO_MAX_PA) {
      handle_baro_failure();
      return;
    }

    baro_fail_count = 0;
    baro_ok         = true;
    pressure_pa     = raw_pa;
    temperature_c   = bmp.temperature;

    float raw_alt_agl = pressure_to_rel_alt_m(pressure_pa, ground_pressure_pa);
    float prev_alt    = alt_agl_m;
    alt_agl_m        += Config::BARO_ALT_ALPHA * (raw_alt_agl - alt_agl_m);

    if (drop_latched) {
      float raw_drop_alt = pressure_to_rel_alt_m(pressure_pa, drop_pressure_pa);
      alt_from_drop_m   += Config::BARO_ALT_ALPHA * (raw_drop_alt - alt_from_drop_m);
    }

    if (dt_s > 0.005f) {
      float raw_vz = (alt_agl_m - prev_alt) / dt_s;
      vertical_speed_mps += Config::BARO_VEL_ALPHA * (raw_vz - vertical_speed_mps);
    }
  }

  void handle_baro_failure() {
    if (baro_fail_count < 255) baro_fail_count++;
    if (baro_fail_count >= 5 && baro_ok) {
      baro_ok = false;
      if (Config::DEBUG) {
        Serial.printf("[BMP388] ERROR: Sensor lost or invalid (raw=%.2f Pa)\n", bmp.pressure);
      }
    }
  }

  bool   isBaroOk()         const { return baro_ok; }
  float  get_alt_agl()      const { return alt_agl_m; }
  float  get_alt_from_drop()const { return alt_from_drop_m; }
  float  get_vertical_spd() const { return vertical_speed_mps; }
  float  get_pressure_pa()  const { return pressure_pa; }

  float  get_yaw()          const { return current_yaw; }
  float  get_yaw_rate()     const { return current_yaw_rate; }
  bool   isIMUOk()          const {
    return imu_on && imu_data && (last_imu_ms > 0) &&
           (millis() - last_imu_ms < Config::IMU_TIMEOUT_MS);
  }

  double get_long()         const { return current_long; }
  double get_lat()          const { return current_lat; }
  float  get_direction()    const { return current_gps; }
  float  get_speed()        const { return current_speed; }
  bool   isGPSGood()        const { return gps_good; }
  bool   isGPSSignal()      const { return gps_signal; }
};
