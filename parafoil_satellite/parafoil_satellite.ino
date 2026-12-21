#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include "Config.hpp"
#include "Servo.hpp"
#include "Sensors.hpp"
#include "Navigation.hpp"
#include "Control.hpp"

Sensors    sensor;
BrakeServo servo;
Navigation nav(sensor, Config::TARGET_LAT, Config::TARGET_LONG, Config::TARGET_ALT);
Control    control(nav, servo);

uint32_t last_PID_ms     = 0;
uint32_t time_dropped_ms = 0;
bool     has_dropped     = false;
bool     canopy_deployed = false;

void setup() {
  Serial.begin(115200);
  delay(200);

  SPI.begin();
  sensor.init_IMU();

  Wire.begin(Config::BMP_SDA, Config::BMP_SCL);
  Wire.setClock(400000);
  sensor.init_BMP388();

  sensor.init_gps(Serial2);

  Serial1.begin(Config::SERVO_BAUD, SERIAL_8N1, Config::SERVO_RX_PIN, Config::SERVO_TX_PIN);
  servo.init(Serial1);

  last_PID_ms = millis();

  if (Config::DEBUG) {
    Serial.println("[Main] Setup complete. Waiting for drop...");
  }
}

void loop() {
  servo.update_health();
  nav.update_flightState();

  uint32_t current_ms = millis();

  if (!has_dropped && nav.isFalling()) {
    has_dropped     = true;
    time_dropped_ms = current_ms;
    sensor.latch_drop_reference();
    if (Config::DEBUG) {
      Serial.println("[Flight] Drop detected! Waiting for canopy inflation...");
    }
  } else if (has_dropped && !canopy_deployed &&
             (current_ms - time_dropped_ms >= Config::DEPLOYMENT_DELAY_MS)) {
    canopy_deployed = true;
    last_PID_ms     = current_ms;
    if (Config::DEBUG) {
      Serial.println("[Flight] Canopy open! Guided flight active.");
    }
  }

  if (canopy_deployed && (current_ms - last_PID_ms >= Config::PID_PERIOD_MS)) {
    float dt_s  = (current_ms - last_PID_ms) / 1000.0f;
    last_PID_ms = current_ms;

    if (dt_s > 0.1f) dt_s = 0.1f;

    control.update_PID_loop(dt_s);
  }
}
