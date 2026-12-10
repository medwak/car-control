# Car Control System (ESP32)

Vehicle control unit for an electric / RC-scale car, written for the ESP32 (Arduino core 3.x).

## Features
- Ignition state machine (OFF → ACC → ON) and P/R/N/D gear selector with interlocks
- Drive motor PWM control with throttle ramping and active braking
- Rate-limited, speed-sensitive servo steering
- Cruise control (PI speed controller)
- Automatic Emergency Braking using front and rear ultrasonic sensors
- Reverse parking beeper
- Battery protection (low = power limit, critical = cutoff)
- Motor thermal derating and shutdown
- Headlights, indicators, hazards, brake and reverse lights
- Central locking with auto-lock above 8 km/h
- Communication-loss failsafe
- Speed and odometer from a wheel hall sensor
- Wi-Fi dashboard, serial command line and event log

## Getting started
1. Open `car_control_system/car_control_system.ino` in the Arduino IDE (ESP32 core 3.x, no extra libraries).
2. Wire the hardware as listed in the header comment of the sketch.
3. Upload, join the Wi-Fi network `CarControl-ESP32` (password `drive1234`), and open http://192.168.4.1.

For bench testing without a battery divider or motor NTC, set `BATTERY_MONITOR_ENABLED` and `TEMP_SENSOR_ENABLED` to `false`.

**Note:** HC-SR04 ECHO pins output 5 V — use a voltage divider before connecting them to the ESP32.

## Serial commands (115200 baud)
Type `help` for the full list: `ign`, `gear`, `t`, `b`, `s`, `head`, `horn`, `lock`, `ind`, `cruise`, `trim`, `status`, `log`.
