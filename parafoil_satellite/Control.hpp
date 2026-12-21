#pragma once
#include <Arduino.h>
#include <math.h>
#include "Config.hpp"
#include "Navigation.hpp"
#include "Servo.hpp"

struct Control {
  Navigation &nav;
  BrakeServo &servo;

  float max_u          =  1.0f;
  float min_u          = -1.0f;
  float old_output     =  0.0f;

  float error          =  0.0f;
  float integral_error =  0.0f;
  float yaw_rate       =  0.0f;

  Control(Navigation &n, BrakeServo &s) : nav(n), servo(s) {}

  void reset_integral() {
    integral_error = 0.0f;
  }

  float get_PID(float dt) {
    error = nav.get_bearing_error();
    yaw_rate = nav.getSensor().isIMUOk() ? nav.getSensor().get_yaw_rate() : 0.0f;

    if (Config::Ki > 0.0f) {
      integral_error += (error * dt);
      float max_error = Config::I_LIMIT / Config::Ki;

      if (integral_error > max_error) {
        integral_error = max_error;
      } else if (integral_error < -max_error) {
        integral_error = -max_error;
      }
    }

    float p_term = Config::Kp * error;
    float i_term = Config::Ki * integral_error;
    float d_term = Config::Kd * yaw_rate;

    float u = p_term + i_term - d_term;

    if (u > max_u) return max_u;
    if (u < min_u) return min_u;
    return u;
  }

  int compute_servo(float new_output, float dt) {
    float corrected_output = 0.0f;

    if (fabsf(new_output) < Config::STEERING_DEADBAND) {
      corrected_output = 0.0f;
    } else {
      float denom = 1.0f - Config::STEERING_DEADBAND;
      float norm  = (denom > 0.01f)
                        ? (fabsf(new_output) - Config::STEERING_DEADBAND) / denom
                        : fabsf(new_output);
      float corrected_magnitude = Config::SLACK + (1.0f - Config::SLACK) * norm;
      corrected_output = (new_output > 0.0f) ? corrected_magnitude : -corrected_magnitude;
    }

    float step = Config::MAX_PULL_PER_SEC * dt;
    if (corrected_output > old_output + step) {
      corrected_output = old_output + step;
    } else if (corrected_output < old_output - step) {
      corrected_output = old_output - step;
    }
    old_output = corrected_output;

    int cmd = Config::SERVO_NEUTRAL +
              (int)(Config::STEERING_DIR * corrected_output * Config::SERVO_MAX_DEFLECTION);

    return constrain(cmd,
                     Config::SERVO_NEUTRAL - Config::SERVO_MAX_DEFLECTION,
                     Config::SERVO_NEUTRAL + Config::SERVO_MAX_DEFLECTION);
  }

  void update_PID_loop(float dt) {
    float output = 0.0f;

    if (!servo.is_online() || servo.is_jammed()) {
      reset_integral();
      old_output = 0.0f;
      servo.disable_torque();
      return;
    }

    if (nav.parafoil_landed()) {
      reset_integral();
      old_output = 0.0f;
      servo.disable_torque();
      return;
    }

    if (nav.checkIfSpiralDeath()) {
      output     = 0.0f;
      old_output = 0.0f;
      reset_integral();
    } else if (!nav.isNavValid()) {
      output = 0.0f;
      reset_integral();
    } else {
      output = get_PID(dt);
    }

    int servo_command = compute_servo(output, dt);
    servo.command_servo(servo_command);
  }
};
