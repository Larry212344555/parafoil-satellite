#pragma once
#include <Arduino.h>
#include <SCServo.h>
#include "Config.hpp"

struct BrakeServo {
  bool online   = false;
  bool centered = false;
  bool jammed   = false;
  int  pos      = 0;

  void init(HardwareSerial &port) {
    st.pSerial   = &port;
    st.IOTimeOut = Config::SERVO_IO_TIMEOUT_MS;

    if (st.Ping(Config::SERVO_ID) == Config::SERVO_ID) {
      online     = true;
      jammed     = false;
      fail_count = 0;

      if (Config::DEBUG) {
        Serial.println("[Servo] Online. Centering to neutral...");
      }
      return_to_neutral();
    } else {
      online   = false;
      centered = false;

      if (Config::DEBUG) {
        Serial.println("[Servo] ERROR: Ping failed (offline)");
      }
    }
  }

  void return_to_neutral() {
    if (!online || jammed) return;

    st.EnableTorque(Config::SERVO_ID, 1);
    st.WritePosEx(Config::SERVO_ID,
                  (s16)Config::SERVO_NEUTRAL,
                  Config::CENTER_SPEED,
                  Config::CENTER_ACC);
    center_start_ms  = millis();
    centering_active = true;
  }

  void update_health() {
    uint32_t now = millis();
    if (now - last_health_ms < Config::HEALTH_PERIOD_MS) return;
    last_health_ms = now;

    if (st.FeedBack(Config::SERVO_ID) != -1) {
      fail_count = 0;
      online     = true;
      pos        = st.ReadPos(-1);
      centered   = (abs(pos - Config::SERVO_NEUTRAL) <= Config::CENTER_TOLERANCE);

      if (centering_active) {
        if (centered) {
          centering_active = false;
          if (Config::DEBUG) {
            Serial.printf("[Servo] Centered at %d ticks\n", pos);
          }
        } else if (now - center_start_ms > Config::CENTER_TIMEOUT_MS) {
          st.EnableTorque(Config::SERVO_ID, 0);
          jammed           = true;
          centering_active = false;
          if (Config::DEBUG) {
            Serial.printf("[Servo] ERROR: Jammed during centering (pos=%d)\n", pos);
          }
        }
      }
    } else {
      if (fail_count < 255) fail_count++;
      if (fail_count >= 3 && online) {
        online   = false;
        centered = false;
        if (Config::DEBUG) {
          Serial.println("[Servo] ERROR: Lost communication");
        }
      }
    }
  }

  void command_servo(int target_ticks) {
    if (!online || jammed || centering_active) return;

    int min_tick = constrain(Config::SERVO_NEUTRAL - Config::SERVO_MAX_DEFLECTION, 0, 4095);
    int max_tick = constrain(Config::SERVO_NEUTRAL + Config::SERVO_MAX_DEFLECTION, 0, 4095);
    int safe_cmd = constrain(target_ticks, min_tick, max_tick);

    st.WritePosEx(Config::SERVO_ID, (s16)safe_cmd, 0, 0);
  }

  void disable_torque() {
    centering_active = false;
    if (online) {
      st.EnableTorque(Config::SERVO_ID, 0);
    }
  }

  bool is_ready()    const { return online && centered && !jammed; }
  bool is_online()   const { return online; }
  bool is_centered() const { return centered; }
  bool is_jammed()   const { return jammed; }
  int  get_pos()     const { return pos; }

private:
  SMS_STS  st;
  uint8_t  fail_count       = 0;
  uint32_t last_health_ms   = 0;
  uint32_t center_start_ms  = 0;
  bool     centering_active = false;
};
