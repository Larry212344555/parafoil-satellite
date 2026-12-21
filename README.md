# Parafoil Satellite

Arduino firmware for an ESP32 that steers a parafoil toward a GPS waypoint. It estimates descent from barometric pressure, tracks heading with GNSS and an IMU, and commands a single brake servo.

> **Prototype** · The configured waypoint is **0° latitude, 0° longitude**. The servo can move to neutral during startup. The sketch assumes canopy inflation 3.5 seconds after detecting a drop. It has no sensor to confirm deployment.

## Open the sketch

1. In Arduino IDE, install the ESP32 board package and select your ESP32 board.
2. Install the libraries below and their dependencies. Use the header names to identify compatible versions.
3. Open [parafoil_satellite.ino](parafoil_satellite/parafoil_satellite.ino) and choose **Verify** to compile. The sketch and its five headers belong in the same directory.

| Component | Library | Header |
| --- | --- | --- |
| u-blox GNSS | SparkFun u-blox GNSS Arduino Library | `SparkFun_u-blox_GNSS_Arduino_Library.h` |
| BNO085 IMU | Adafruit BNO08x | `Adafruit_BNO08x.h` |
| BMP388 barometer | Adafruit BMP3XX Library | `Adafruit_BMP3XX.h` |
| Serial brake servo | SCServo with `SMS_STS` support | `SCServo.h` |

## Configured connections

GPIO numbers and UART directions are from the ESP32's perspective. Check them against the actual wiring. Debug messages use the serial monitor at **115200 baud**.

| Device | Interface | ESP32 configuration |
| --- | --- | --- |
| GNSS | Serial2 | RX 33, TX 32. Tries 38400 baud first, then 9600. |
| IMU | SPI | Board default SPI bus, CS 27, interrupt 26, reset 25 |
| Barometer | I²C | SDA 21, SCL 22, address `0x77` |
| Brake servo | Serial1 | RX 16, TX 17, 1000000 baud, servo ID 1 |

## How guidance works

The [main loop](parafoil_satellite/parafoil_satellite.ino) checks servo health and updates the navigation estimate. A vertical speed below −1.5 m/s for one second triggers drop detection. After the deployment delay, the loop requests steering updates every 20 ms.

| File | Responsibility |
| --- | --- |
| [Config.hpp](parafoil_satellite/Config.hpp) | Waypoint, GPIO assignments, timing, thresholds, gains and servo limits |
| [Sensors.hpp](parafoil_satellite/Sensors.hpp) | GNSS fixes, IMU orientation and yaw rate, pressure calibration and vertical speed |
| [Navigation.hpp](parafoil_satellite/Navigation.hpp) | Course over ground, temporary IMU heading fallback, bearing error and flight state detection |
| [Control.hpp](parafoil_satellite/Control.hpp) | Steering correction, deadband, rate limits and responses to invalid navigation or landing |
| [Servo.hpp](parafoil_satellite/Servo.hpp) | Servo startup, centering, position feedback, torque and communication checks |

The bearing calculation uses latitude and longitude only. The firmware stores `TARGET_ALT` but does not use it for steering. The default integral gain is zero. Hardware behavior and flight performance have not been verified for this snapshot.
