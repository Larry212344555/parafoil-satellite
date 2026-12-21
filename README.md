# Satellite Parafoil

I'm using an ESP32 and a single STS3215 servo to steer a parafoil as it carries a satellite payload toward a chosen landing point. The servo pulls on the parafoil's brake lines to turn it left or right.

## How it steers

The ESP32 watches for a sustained drop in altitude using the barometer. Once it detects a drop, it waits 3.5 seconds to give the canopy time to open before it starts steering.

The GPS tells the controller where the payload is and which way it's moving over the ground. The controller compares that direction with the bearing to the landing point. The difference tells it which way to turn and how much brake to apply.

The gyroscope measures how fast the payload is turning. If it's already turning toward the target, the controller reduces the steering correction to limit overshoot. The steering loop is set to run every 20 ms.

## Hardware

| Component | Connection to the ESP32 |
| --- | --- |
| u-blox GPS receiver | Serial2 · RX 33, TX 32 |
| BNO085 inertial measurement unit | SPI · CS 27, INT 26, reset 25 |
| BMP388 barometer | I²C · SDA 21, SCL 22, address `0x77` |
| STS3215 servo | Serial1 · RX 16, TX 17, 1,000,000 baud, servo ID 1 |

## Code

Start with [parafoil_satellite.ino](parafoil_satellite/parafoil_satellite.ino) for the startup sequence and main loop.

- [Sensors.hpp](parafoil_satellite/Sensors.hpp) reads the GPS, IMU and barometer.
- [Navigation.hpp](parafoil_satellite/Navigation.hpp) calculates the bearing to the target and detects descent and landing.
- [Control.hpp](parafoil_satellite/Control.hpp) converts the steering correction into a servo position and limits how quickly it can change.
- [Servo.hpp](parafoil_satellite/Servo.hpp) sends commands to the servo and checks its position.
- [Config.hpp](parafoil_satellite/Config.hpp) holds the target coordinates, pin assignments, control gains and servo limits.

## Building the sketch

Open the sketch in Arduino IDE and select your ESP32 board. Install the SparkFun u-blox GNSS Arduino Library, Adafruit BNO08x, Adafruit BMP3XX Library and SCServo (`SMS_STS`), then click **Verify** to compile.

Before running the sketch, set `TARGET_LAT` and `TARGET_LONG` in `Config.hpp` and check the pin assignments against your wiring. The servo centers on startup. Serial output is set to 115200 baud.
