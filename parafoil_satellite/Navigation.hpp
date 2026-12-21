#pragma once
#include <Arduino.h>
#include <math.h>
#include "Config.hpp"
#include "Sensors.hpp"

struct Navigation {
  Sensors &sensor;

  double target_lat      = 0.0;
  double target_long     = 0.0;
  float  target_alt      = 0.0f;

  double current_lat     = 0.0;
  double current_long    = 0.0;
  float  target_bearing  = 0.0f;
  float  current_bearing = 0.0f;

  bool     fall_timer_active   = false;
  uint32_t fall_start_ms       = 0;

  bool     has_landed          = false;
  bool     landed_timer_active = false;
  uint32_t landed_timer_ms     = 0;

  bool     spiral_active       = false;
  uint32_t spiral_start_ms     = 0;

  float    yaw_offset          = 0.0f;
  bool     yaw_offset_valid    = false;
  bool     heading_valid       = false;
  uint32_t last_gps_cog_ms     = 0;

  Navigation(Sensors &s, double lat, double lon, float alt)
      : sensor(s), target_lat(lat), target_long(lon), target_alt(alt) {}

  static float wrap360(float deg) {
    deg = fmodf(deg, 360.0f);
    if (deg < 0.0f) deg += 360.0f;
    return deg;
  }

  static float wrap180(float deg) {
    while (deg >  180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
  }

  void update_flightState() {
    sensor.update_IMU();
    sensor.update_GPS();
    sensor.update_BMP388();

    if (sensor.isGPSSignal()) {
      current_lat  = sensor.get_lat();
      current_long = sensor.get_long();
    }

    update_heading();
  }

  void update_heading() {
    bool  gps_cog_ok = sensor.isGPSGood();
    bool  imu_ok     = sensor.isIMUOk();
    float imu_yaw    = sensor.get_yaw();

    if (gps_cog_ok) {
      float gps_cog   = sensor.get_direction();
      current_bearing = gps_cog;
      heading_valid   = true;
      last_gps_cog_ms = millis();

      if (imu_ok) {
        float measured_offset = wrap180(gps_cog - imu_yaw);
        if (!yaw_offset_valid) {
          yaw_offset       = measured_offset;
          yaw_offset_valid = true;
        } else {
          float diff = wrap180(measured_offset - yaw_offset);
          yaw_offset = wrap180(yaw_offset + Config::YAW_OFFSET_ALPHA * diff);
        }
      }
    } else if (imu_ok && yaw_offset_valid &&
               (millis() - last_gps_cog_ms <= Config::IMU_FALLBACK_MAX_MS)) {
      current_bearing = wrap360(imu_yaw + yaw_offset);
      heading_valid   = true;
    } else {
      heading_valid = false;
    }
  }

  float getTargetBearing() {
    double d_lat  = target_lat - current_lat;
    double d_long = (target_long - current_long) * cos(current_lat * DEG_TO_RAD);

    float bearing = (float)(atan2(d_long, d_lat) * RAD_TO_DEG);
    return wrap360(bearing);
  }

  float get_bearing_error() {
    target_bearing = getTargetBearing();
    return wrap180(target_bearing - current_bearing);
  }

  Sensors &getSensor() {
    return sensor;
  }

  bool isFalling() {
    bool sinking_now = sensor.isBaroOk() &&
                       (sensor.get_vertical_spd() < Config::FALL_SINK_THRESH_MPS);

    if (sinking_now) {
      if (!fall_timer_active) {
        fall_start_ms     = millis();
        fall_timer_active = true;
      }
      if (millis() - fall_start_ms >= Config::FALL_CONFIRM_MS) {
        return true;
      }
    } else {
      fall_timer_active = false;
    }
    return false;
  }

  bool isNavValid() {
    return sensor.isGPSSignal() && heading_valid;
  }

  bool checkIfSpiralDeath() {
    bool fast_sink = sensor.isBaroOk() &&
                     (sensor.get_vertical_spd() < Config::SPIRAL_SINK_THRESH_MPS);
    bool fast_spin = sensor.isIMUOk() &&
                     (fabsf(sensor.get_yaw_rate()) > Config::SPIRAL_YAW_RATE_DPS);

    if (fast_sink || fast_spin) {
      spiral_active   = true;
      spiral_start_ms = millis();
      return true;
    }

    if (spiral_active) {
      if (millis() - spiral_start_ms < Config::SPIRAL_HOLD_MS) {
        return true;
      }
      spiral_active = false;
    }

    return false;
  }

  bool parafoil_landed() {
    if (has_landed) return true;

    bool baro_still = sensor.isBaroOk() &&
                      (fabsf(sensor.get_vertical_spd()) < Config::LANDED_VZ_THRESH_MPS);
    bool gps_still  = !sensor.isGPSSignal() ||
                      (sensor.get_speed() < Config::LANDED_SPD_THRESH_MPS);

    if (baro_still && gps_still) {
      if (!landed_timer_active) {
        landed_timer_ms     = millis();
        landed_timer_active = true;
      }
      if (millis() - landed_timer_ms >= Config::LANDED_CONFIRM_MS) {
        has_landed = true;
        return true;
      }
    } else {
      landed_timer_active = false;
    }

    return false;
  }
};
