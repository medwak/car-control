/*
 * ============================================================================
 *  CAR CONTROL SYSTEM  —  ESP32 (Arduino core 3.x)
 * ============================================================================
 *  A vehicle control unit for an electric car / RC-scale car:
 *
 *   - Ignition state machine        OFF -> ACC -> ON
 *   - Gear selector                 P / R / N / D with interlocks
 *   - Drive motor control           PWM + direction, throttle ramping,
 *                                   active (regenerative-style) braking
 *   - Steering                      servo, rate-limited, speed-sensitive
 *   - Cruise control                PI speed controller with bumpless start
 *   - Automatic Emergency Braking   front & rear ultrasonic sensors,
 *                                   speed-dependent stopping distance
 *   - Parking sensor beeper         rear distance beeps while in reverse
 *   - Battery protection            low = 50% power limit, critical = cutoff
 *   - Motor thermal protection      linear derating, shutdown when hot
 *   - Lights                        headlights, indicators, hazard, brake,
 *                                   reverse light; auto-hazard on emergency
 *   - Central locking               auto-lock above 8 km/h, no unlock moving
 *   - Communication failsafe        brakes if the controller goes silent
 *   - Speed + odometer              wheel hall/encoder sensor
 *   - Wi-Fi dashboard               phone/PC remote control at 192.168.4.1
 *   - Serial command line           115200 baud, type "help"
 *   - Event log                     last 24 events (web + serial)
 *
 *  ---------------------------------------------------------------------------
 *  WIRING (ESP32 DevKit V1)
 *  ---------------------------------------------------------------------------
 *   Drive motor driver (L298N / BTS7960 / similar H-bridge)
 *     ENA / PWM ............ GPIO 25
 *     IN1 .................. GPIO 26
 *     IN2 .................. GPIO 27
 *   Steering servo signal .. GPIO 13   (power the servo from its own 5-6 V)
 *   Headlights ............. GPIO 23   (via MOSFET/relay)
 *   Brake lights ........... GPIO 22
 *   Left indicator ......... GPIO 21
 *   Right indicator ........ GPIO 19
 *   Reverse light .......... GPIO 18
 *   Horn / buzzer .......... GPIO 5
 *   Door lock relay ........ GPIO 4    (HIGH = locked)
 *   Front HC-SR04  TRIG/ECHO GPIO 16 / 17
 *   Rear  HC-SR04  TRIG/ECHO GPIO 32 / 33
 *     !! HC-SR04 ECHO is 5 V — use a divider (e.g. 1k/2k) to 3.3 V !!
 *   Battery voltage divider  GPIO 34   (100k top / 22k bottom for 3S pack)
 *   Motor NTC (10k, B3950) . GPIO 35   (10k from 3.3 V to pin, NTC pin->GND)
 *   Wheel hall sensor ...... GPIO 39   (needs external pull-up)
 *   All grounds common.
 *
 *  Wi-Fi: connect to "CarControl-ESP32" (password "drive1234"),
 *         open http://192.168.4.1
 *
 *  Bench testing without battery/NTC wired? Set BATTERY_MONITOR_ENABLED /
 *  TEMP_SENSOR_ENABLED to false, otherwise protection will block driving.
 * ============================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <stdarg.h>
#include <math.h>

// ============================================================================
//  PINS
// ============================================================================
constexpr uint8_t PIN_MOTOR_PWM   = 25;
constexpr uint8_t PIN_MOTOR_IN1   = 26;
constexpr uint8_t PIN_MOTOR_IN2   = 27;
constexpr uint8_t PIN_STEER_SERVO = 13;
constexpr uint8_t PIN_HEADLIGHT   = 23;
constexpr uint8_t PIN_BRAKE_LIGHT = 22;
constexpr uint8_t PIN_IND_LEFT    = 21;
constexpr uint8_t PIN_IND_RIGHT   = 19;
constexpr uint8_t PIN_REVERSE     = 18;
constexpr uint8_t PIN_HORN        = 5;
constexpr uint8_t PIN_DOOR_LOCK   = 4;
constexpr uint8_t PIN_FRONT_TRIG  = 16;
constexpr uint8_t PIN_FRONT_ECHO  = 17;
constexpr uint8_t PIN_REAR_TRIG   = 32;
constexpr uint8_t PIN_REAR_ECHO   = 33;
constexpr uint8_t PIN_BATTERY     = 34;
constexpr uint8_t PIN_MOTOR_TEMP  = 35;
constexpr uint8_t PIN_WHEEL       = 39;

// ============================================================================
//  CONFIGURATION
// ============================================================================
constexpr char AP_SSID[] = "CarControl-ESP32";
constexpr char AP_PASS[] = "drive1234";          // min 8 characters

// Motor PWM
constexpr uint32_t MOTOR_PWM_FREQ = 20000;       // 20 kHz, inaudible
constexpr uint8_t  MOTOR_PWM_BITS = 10;
constexpr uint32_t MOTOR_PWM_MAX  = (1u << MOTOR_PWM_BITS) - 1;

// Steering servo
constexpr uint32_t SERVO_FREQ      = 50;
constexpr uint8_t  SERVO_BITS      = 16;
constexpr int      SERVO_CENTER_US = 1500;
constexpr int      SERVO_RANGE_US  = 500;        // +/- from center
int steerTrimUs = 0;                             // adjustable at runtime

// Wheel / speed
constexpr float   WHEEL_DIAMETER_M = 0.065f;
constexpr uint8_t PULSES_PER_REV   = 20;

// Battery (3S Li-ion defaults)
constexpr bool  BATTERY_MONITOR_ENABLED = true;
constexpr float BATT_DIVIDER  = (100.0f + 22.0f) / 22.0f;
constexpr float BATT_LOW_V    = 10.5f;
constexpr float BATT_CRIT_V   = 9.9f;
constexpr float BATT_HYST_V   = 0.3f;

// Motor temperature
constexpr bool  TEMP_SENSOR_ENABLED  = true;
constexpr float NTC_R_FIXED          = 10000.0f;
constexpr float NTC_R25              = 10000.0f;
constexpr float NTC_BETA             = 3950.0f;
constexpr float TEMP_DERATE_START_C  = 70.0f;
constexpr float TEMP_SHUTDOWN_C      = 90.0f;
constexpr float TEMP_FAULT_LIMIT     = 40.0f;    // % power if sensor fails

// Driving dynamics
constexpr float THROTTLE_RAMP_PER_S = 120.0f;    // % per second (accel)
constexpr float STEER_RATE_PER_S    = 400.0f;    // % per second
constexpr float REVERSE_MAX_PCT     = 40.0f;
constexpr float LOW_BATT_LIMIT_PCT  = 50.0f;

// Cruise control
constexpr float CRUISE_MIN_KMH = 3.0f;
constexpr float CRUISE_MAX_KMH = 30.0f;
constexpr float CRUISE_KP      = 6.0f;
constexpr float CRUISE_KI      = 3.0f;

// Safety
constexpr uint32_t CMD_TIMEOUT_MS  = 1000;       // failsafe after silence
constexpr float    AEB_BASE_CM     = 25.0f;      // stopping distance at 0
constexpr float    AEB_CM_PER_KMH  = 8.0f;       // + per km/h
constexpr uint32_t AEB_HOLD_MS     = 1500;
constexpr float    SONAR_MAX_CM    = 400.0f;
constexpr float    PARK_BEEP_CM    = 80.0f;
constexpr float    AUTOLOCK_KMH    = 8.0f;

// ============================================================================
//  STATE
// ============================================================================
enum Ignition : uint8_t { IGN_OFF, IGN_ACC, IGN_ON };
enum Gear     : uint8_t { GEAR_P, GEAR_R, GEAR_N, GEAR_D };
enum Indicator: uint8_t { IND_OFF, IND_LEFT, IND_RIGHT, IND_HAZARD };

const char  GEAR_CHARS[]  = "prnd";
const char* IGN_NAMES[]   = { "off", "acc", "on" };
const char* IND_NAMES[]   = { "off", "left", "right", "hazard" };

struct DriverInput {                 // what the driver is asking for
  float throttle = 0;                // 0..100 %
  float brake    = 0;                // 0..100 %
  float steer    = 0;                // -100 (left) .. 100 (right)
} cmd;

struct Car {
  Ignition  ign  = IGN_OFF;
  Gear      gear = GEAR_P;
  Indicator ind  = IND_OFF;
  bool headlights = false, horn = false, locked = true;

  bool  cruise = false;
  float cruiseTarget = 0, cruiseI = 0;

  // measurements
  float speedKmh = 0, odometerM = 0;
  float battV = 0, motorTempC = 25;
  float frontCm = SONAR_MAX_CM, frontPrevCm = SONAR_MAX_CM;
  float rearCm  = SONAR_MAX_CM, rearPrevCm  = SONAR_MAX_CM;

  // outputs
  float throttleOut = 0, brakeLevel = 0, steerOut = 0, powerLimit = 100;

  // protection flags
  bool aeb = false, failsafe = false;
  bool battLow = false, battCrit = false;
  bool overTemp = false, tempFault = false;
  uint32_t aebUntil = 0;
  uint32_t lastCmdMs = 0;
} car;

WebServer server(80);

volatile uint32_t wheelPulses = 0;
volatile uint32_t lastPulseUs = 0;
portMUX_TYPE wheelMux = portMUX_INITIALIZER_UNLOCKED;

uint32_t tCtrl = 0, tSlow = 0;

// ============================================================================
//  EVENT LOG
// ============================================================================
constexpr uint8_t LOG_SIZE = 24;
struct LogEntry { uint32_t t; char msg[56]; };
LogEntry logBuf[LOG_SIZE];
uint8_t logHead = 0, logCount = 0;

void logEvent(const char* fmt, ...) {
  LogEntry& e = logBuf[logHead];
  e.t = millis();
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(e.msg, sizeof(e.msg), fmt, ap);
  va_end(ap);
  logHead = (logHead + 1) % LOG_SIZE;
  if (logCount < LOG_SIZE) logCount++;
  Serial.printf("[%8.1fs] %s\n", e.t / 1000.0, e.msg);
}

String logText() {                   // newest first
  String s;
  for (int i = 0; i < logCount; i++) {
    int idx = (logHead - 1 - i + LOG_SIZE) % LOG_SIZE;
    char line[80];
    snprintf(line, sizeof(line), "[%7.1fs] %s\n", logBuf[idx].t / 1000.0, logBuf[idx].msg);
    s += line;
  }
  return s;
}

// ============================================================================
//  COMMANDS (shared by web and serial). Return nullptr on success,
//  or a human-readable reason the command was refused.
// ============================================================================
void cancelCruise(const char* reason) {
  if (!car.cruise) return;
  car.cruise = false;
  car.cruiseI = 0;
  logEvent("Cruise cancelled (%s)", reason);
}

const char* setIgnition(Ignition target) {
  if (target == car.ign) return nullptr;
  if (target == IGN_OFF && car.gear != GEAR_P) return "Shift to P before switching off";
  if (target != IGN_ON && car.speedKmh > 1.0f) return "Cannot leave ON while moving";

  car.ign = target;
  if (target != IGN_ON) {
    cmd = DriverInput();
    cancelCruise("ignition");
  }
  if (target == IGN_OFF) {
    car.horn = false;
    if (car.ind != IND_HAZARD) car.ind = IND_OFF;   // hazards work with key off
  }
  logEvent("Ignition -> %s", IGN_NAMES[target]);
  return nullptr;
}

const char* setGear(Gear g) {
  if (car.ign != IGN_ON)        return "Ignition must be ON to change gear";
  if (g == car.gear)            return nullptr;
  if (car.speedKmh > 1.0f)      return "Stop the car before changing gear";
  if (cmd.throttle > 5.0f)      return "Release the throttle before changing gear";
  car.gear = g;
  cancelCruise("gear change");
  logEvent("Gear -> %c", toupper(GEAR_CHARS[g]));
  return nullptr;
}

const char* setLock(bool lock) {
  if (!lock && car.speedKmh > 1.0f) return "Cannot unlock while moving";
  if (lock != car.locked) {
    car.locked = lock;
    logEvent("Doors %s", lock ? "locked" : "unlocked");
  }
  return nullptr;
}

const char* setCruise(float target) {           // target < 0 => current speed
  if (car.ign != IGN_ON || car.gear != GEAR_D) return "Cruise needs ignition ON and gear D";
  if (car.aeb || car.failsafe)                 return "Cruise unavailable during safety intervention";
  if (target < 0) {
    if (car.speedKmh < CRUISE_MIN_KMH)         return "Reach 3 km/h before setting cruise";
    target = car.speedKmh;
  }
  car.cruiseTarget = constrain(target, CRUISE_MIN_KMH, CRUISE_MAX_KMH);
  car.cruiseI = car.throttleOut;                // bumpless engagement
  car.cruise = true;
  logEvent("Cruise set %.1f km/h", car.cruiseTarget);
  return nullptr;
}

void touchLink() {
  car.lastCmdMs = millis();
  if (car.failsafe) {
    car.failsafe = false;
    cmd.brake = 0;
    logEvent("Link restored - failsafe cleared");
  }
}

const char* applyKV(String k, String v) {
  k.trim(); k.toLowerCase();
  v.trim(); v.toLowerCase();
  if (v == "on"  && k != "ign")                 v = "1";
  if (v == "off" && k != "ign" && k != "ind")   v = "0";

  if (k == "throttle" || k == "t") { cmd.throttle = constrain(v.toFloat(), 0.0f, 100.0f); return nullptr; }
  if (k == "brake"    || k == "b") { cmd.brake    = constrain(v.toFloat(), 0.0f, 100.0f); return nullptr; }
  if (k == "steer"    || k == "s") { cmd.steer    = constrain(v.toFloat(), -100.0f, 100.0f); return nullptr; }

  if (k == "ign") {
    if (v == "off") return setIgnition(IGN_OFF);
    if (v == "acc") return setIgnition(IGN_ACC);
    if (v == "on")  return setIgnition(IGN_ON);
    return "ign: off | acc | on";
  }
  if (k == "gear") {
    const char* p = (v.length() == 1) ? strchr(GEAR_CHARS, v[0]) : nullptr;
    if (!p) return "gear: p | r | n | d";
    return setGear((Gear)(p - GEAR_CHARS));
  }
  if (k == "ind") {
    for (uint8_t i = 0; i < 4; i++) {
      if (v == IND_NAMES[i]) {
        if (i != IND_HAZARD && i != IND_OFF && car.ign == IGN_OFF) return "Indicators need ACC or ON";
        car.ind = (Indicator)i;
        return nullptr;
      }
    }
    return "ind: off | left | right | hazard";
  }
  if (k == "head") {
    if (v == "1" && car.ign == IGN_OFF) return "Headlights need ACC or ON";
    car.headlights = (v == "1");
    return nullptr;
  }
  if (k == "horn") {
    if (v == "1" && car.ign == IGN_OFF) return "Horn needs ACC or ON";
    car.horn = (v == "1");
    return nullptr;
  }
  if (k == "lock")   return setLock(v == "1");
  if (k == "cruise") {
    if (v == "0") { cancelCruise("driver"); return nullptr; }
    float t = v.toFloat();
    return setCruise(t > 1.5f ? t : -1.0f);
  }
  if (k == "trim") {
    steerTrimUs = constrain((int)v.toInt(), -200, 200);
    logEvent("Steering trim %d us", steerTrimUs);
    return nullptr;
  }
  if (k == "ping") return nullptr;
  return "Unknown command";
}

// ============================================================================
//  SENSORS
// ============================================================================
void IRAM_ATTR onWheelPulse() {
  uint32_t t = micros();
  portENTER_CRITICAL_ISR(&wheelMux);
  if (t - lastPulseUs > 500) {           // debounce
    wheelPulses++;
    lastPulseUs = t;
  }
  portEXIT_CRITICAL_ISR(&wheelMux);
}

float readSonarCm(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, 25000);
  if (us == 0) return SONAR_MAX_CM;      // nothing in range
  return fminf(us / 58.0f, SONAR_MAX_CM);
}

void updateSonar(uint32_t now) {         // alternate to avoid cross-talk
  static uint32_t last = 0;
  static bool front = true;
  if (now - last < 35) return;
  last = now;
  if (front) { car.frontPrevCm = car.frontCm; car.frontCm = readSonarCm(PIN_FRONT_TRIG, PIN_FRONT_ECHO); }
  else       { car.rearPrevCm  = car.rearCm;  car.rearCm  = readSonarCm(PIN_REAR_TRIG,  PIN_REAR_ECHO);  }
  front = !front;
}

void updateSpeed(float dt) {
  uint32_t p;
  portENTER_CRITICAL(&wheelMux);
  p = wheelPulses;
  wheelPulses = 0;
  portEXIT_CRITICAL(&wheelMux);

  float dist = (p / (float)PULSES_PER_REV) * PI * WHEEL_DIAMETER_M;
  car.odometerM += dist;
  float kmh = (dist / dt) * 3.6f;
  car.speedKmh = 0.6f * car.speedKmh + 0.4f * kmh;
  if (car.speedKmh < 0.05f) car.speedKmh = 0;
}

void updateBattery() {
  if (!BATTERY_MONITOR_ENABLED) { car.battV = 12.0f; return; }
  static bool first = true;
  float v = analogReadMilliVolts(PIN_BATTERY) / 1000.0f * BATT_DIVIDER;
  car.battV = first ? v : 0.8f * car.battV + 0.2f * v;
  first = false;

  if (!car.battCrit && car.battV < BATT_CRIT_V) { car.battCrit = true; cancelCruise("battery"); logEvent("BATTERY CRITICAL %.2f V - drive cut", car.battV); }
  else if (car.battCrit && car.battV > BATT_CRIT_V + BATT_HYST_V) { car.battCrit = false; logEvent("Battery recovered from critical"); }

  if (!car.battLow && car.battV < BATT_LOW_V) { car.battLow = true; logEvent("Battery low %.2f V - power limited", car.battV); }
  else if (car.battLow && car.battV > BATT_LOW_V + BATT_HYST_V) { car.battLow = false; logEvent("Battery OK %.2f V", car.battV); }
}

void updateTemperature() {
  if (!TEMP_SENSOR_ENABLED) { car.motorTempC = 25; car.tempFault = false; return; }
  float v = analogReadMilliVolts(PIN_MOTOR_TEMP) / 1000.0f;
  bool fault = (v < 0.05f || v > 3.25f);         // open or shorted NTC
  if (fault != car.tempFault) {
    car.tempFault = fault;
    logEvent(fault ? "Motor temp sensor FAULT - power limited" : "Motor temp sensor OK");
  }
  if (fault) return;

  float r = NTC_R_FIXED * v / (3.3f - v);
  float tK = 1.0f / (1.0f / 298.15f + logf(r / NTC_R25) / NTC_BETA);
  car.motorTempC = 0.8f * car.motorTempC + 0.2f * (tK - 273.15f);

  bool hot = car.motorTempC >= TEMP_DERATE_START_C;
  if (hot != car.overTemp) {
    car.overTemp = hot;
    logEvent(hot ? "Motor hot %.0f C - derating" : "Motor temp normal %.0f C", car.motorTempC);
  }
}

// ============================================================================
//  CONTROL LOOP (50 Hz)
// ============================================================================
void controlStep(float dt, uint32_t now) {
  bool linkLost = (now - car.lastCmdMs) > CMD_TIMEOUT_MS;

  // ---- Communication failsafe ----
  if (linkLost) car.horn = false;
  if (linkLost && car.ign == IGN_ON && !car.failsafe &&
      (cmd.throttle > 0 || car.cruise || car.speedKmh > 0.5f)) {
    car.failsafe = true;
    cmd.throttle = 0;
    cancelCruise("link lost");
    logEvent("FAILSAFE: no commands for %lu ms - braking", (unsigned long)CMD_TIMEOUT_MS);
  }

  // ---- Automatic Emergency Braking ----
  float stopCm = AEB_BASE_CM + AEB_CM_PER_KMH * car.speedKmh;
  bool wantsMotion = cmd.throttle > 0 || car.cruise || car.speedKmh > 0.5f;
  bool frontBlocked = fmaxf(car.frontCm, car.frontPrevCm) < stopCm;   // 2 readings agree
  bool rearBlocked  = fmaxf(car.rearCm,  car.rearPrevCm)  < stopCm;
  bool obstacle = car.ign == IGN_ON && wantsMotion &&
                  ((car.gear == GEAR_D && frontBlocked) || (car.gear == GEAR_R && rearBlocked));
  if (obstacle) {
    if (!car.aeb) {
      cancelCruise("AEB");
      logEvent("AEB: obstacle %.0f cm %s at %.1f km/h",
               car.gear == GEAR_D ? car.frontCm : car.rearCm,
               car.gear == GEAR_D ? "ahead" : "behind", car.speedKmh);
    }
    car.aeb = true;
    car.aebUntil = now + AEB_HOLD_MS;
  } else if (car.aeb && (int32_t)(now - car.aebUntil) > 0) {
    car.aeb = false;
    logEvent("AEB released");
  }

  // ---- Power limit from battery & temperature ----
  float limit = 100;
  if (car.battCrit)      limit = 0;
  else if (car.battLow)  limit = LOW_BATT_LIMIT_PCT;
  if (car.tempFault) {
    limit = fminf(limit, TEMP_FAULT_LIMIT);
  } else if (car.motorTempC >= TEMP_SHUTDOWN_C) {
    limit = 0;
  } else if (car.motorTempC >= TEMP_DERATE_START_C) {
    float k = (TEMP_SHUTDOWN_C - car.motorTempC) / (TEMP_SHUTDOWN_C - TEMP_DERATE_START_C);
    limit = fminf(limit, 100.0f * k);
  }
  if (car.gear == GEAR_R) limit = fminf(limit, REVERSE_MAX_PCT);
  car.powerLimit = limit;

  // ---- Throttle target ----
  float target = 0;
  bool drivable = car.ign == IGN_ON && (car.gear == GEAR_D || car.gear == GEAR_R) && !car.failsafe;
  if (drivable) {
    if (car.cruise && cmd.brake > 5.0f) cancelCruise("brake");
    if (car.cruise) {
      float err = car.cruiseTarget - car.speedKmh;
      car.cruiseI = constrain(car.cruiseI + CRUISE_KI * err * dt, 0.0f, 80.0f);
      target = constrain(CRUISE_KP * err + car.cruiseI, 0.0f, 100.0f);
      target = fmaxf(target, cmd.throttle);            // driver can override upward
    } else {
      target = cmd.throttle;
    }
    if (cmd.brake > 0) target = 0;
  }
  if (car.aeb) target = 0;
  target = fminf(target, limit);

  // Ramp up gently, cut instantly
  float maxUp = THROTTLE_RAMP_PER_S * dt;
  car.throttleOut = (target > car.throttleOut) ? fminf(target, car.throttleOut + maxUp) : target;

  // ---- Brake level ----
  float brake = 0;
  if (car.ign == IGN_ON) {
    if (car.gear == GEAR_P) brake = 100;               // park hold
    brake = fmaxf(brake, cmd.brake);
    if (car.failsafe) brake = fmaxf(brake, 60.0f);
    if (car.aeb)      brake = 100;
  }
  car.brakeLevel = brake;
  if (brake > 0) car.throttleOut = 0;

  // ---- Auto-lock ----
  if (car.speedKmh > AUTOLOCK_KMH && !car.locked) {
    car.locked = true;
    logEvent("Auto-lock at %.0f km/h", car.speedKmh);
  }
}

void applyMotor() {
  if (car.ign != IGN_ON) {                              // power stage off
    digitalWrite(PIN_MOTOR_IN1, LOW);
    digitalWrite(PIN_MOTOR_IN2, LOW);
    ledcWrite(PIN_MOTOR_PWM, 0);
    return;
  }
  if (car.brakeLevel > 0) {                             // short-brake
    digitalWrite(PIN_MOTOR_IN1, HIGH);
    digitalWrite(PIN_MOTOR_IN2, HIGH);
    ledcWrite(PIN_MOTOR_PWM, (uint32_t)(car.brakeLevel / 100.0f * MOTOR_PWM_MAX));
    return;
  }
  if (car.throttleOut <= 0 || car.gear == GEAR_N || car.gear == GEAR_P) {  // coast
    digitalWrite(PIN_MOTOR_IN1, LOW);
    digitalWrite(PIN_MOTOR_IN2, LOW);
    ledcWrite(PIN_MOTOR_PWM, 0);
    return;
  }
  bool forward = (car.gear == GEAR_D);
  digitalWrite(PIN_MOTOR_IN1, forward ? HIGH : LOW);
  digitalWrite(PIN_MOTOR_IN2, forward ? LOW  : HIGH);
  ledcWrite(PIN_MOTOR_PWM, (uint32_t)(car.throttleOut / 100.0f * MOTOR_PWM_MAX));
}

void writeServo(float steerPct) {
  int us = SERVO_CENTER_US + steerTrimUs + (int)(steerPct / 100.0f * SERVO_RANGE_US);
  us = constrain(us, SERVO_CENTER_US - SERVO_RANGE_US - 200, SERVO_CENTER_US + SERVO_RANGE_US + 200);
  uint32_t duty = (uint32_t)((uint64_t)us * ((1u << SERVO_BITS) - 1) / (1000000UL / SERVO_FREQ));
  ledcWrite(PIN_STEER_SERVO, duty);
}

void updateSteering(float dt) {
  float maxSteer = 100.0f - fminf(50.0f, car.speedKmh * 2.0f);   // less lock at speed
  float target = (car.ign == IGN_ON) ? constrain(cmd.steer, -maxSteer, maxSteer) : car.steerOut;
  float step = STEER_RATE_PER_S * dt;
  car.steerOut += constrain(target - car.steerOut, -step, step);
  writeServo(car.steerOut);
}

void updateLightsAndHorn(uint32_t now) {
  bool powered = car.ign != IGN_OFF;
  bool blinkOn = (now / 400) % 2 == 0;

  Indicator ind = car.ind;
  if (car.aeb || car.failsafe) ind = IND_HAZARD;        // auto hazards

  bool left  = (ind == IND_HAZARD) || (powered && ind == IND_LEFT);
  bool right = (ind == IND_HAZARD) || (powered && ind == IND_RIGHT);
  digitalWrite(PIN_IND_LEFT,  left  && blinkOn);
  digitalWrite(PIN_IND_RIGHT, right && blinkOn);

  digitalWrite(PIN_HEADLIGHT, powered && car.headlights);
  bool brakeLit = car.ign == IGN_ON && (cmd.brake > 0 || car.aeb || car.failsafe);
  digitalWrite(PIN_BRAKE_LIGHT, brakeLit);
  digitalWrite(PIN_REVERSE, car.ign == IGN_ON && car.gear == GEAR_R);

  // Horn + parking beeper (faster beeps as the obstacle gets closer)
  bool horn = powered && car.horn;
  if (car.ign == IGN_ON && car.gear == GEAR_R && car.rearCm < PARK_BEEP_CM) {
    if (car.rearCm < 15) {
      horn = true;                                       // continuous tone
    } else {
      uint32_t period = (uint32_t)(100 + (car.rearCm - 15) / (PARK_BEEP_CM - 15) * 500);
      horn = horn || (now % period) < period / 2;
    }
  }
  digitalWrite(PIN_HORN, horn);
  digitalWrite(PIN_DOOR_LOCK, car.locked);
}

// ============================================================================
//  STATUS JSON
// ============================================================================
#define JB(x) ((x) ? "true" : "false")

size_t buildStatus(char* buf, size_t n) {
  return snprintf(buf, n,
    "{\"ign\":\"%s\",\"gear\":\"%c\",\"ind\":\"%s\",\"head\":%s,\"horn\":%s,\"locked\":%s,"
    "\"cruise\":%s,\"cruiseT\":%.1f,\"speed\":%.2f,\"odo\":%.1f,\"batt\":%.2f,\"temp\":%.1f,"
    "\"front\":%.0f,\"rear\":%.0f,\"thr\":%.1f,\"brake\":%.1f,\"str\":%.1f,\"limit\":%.0f,"
    "\"aeb\":%s,\"failsafe\":%s,\"battLow\":%s,\"battCrit\":%s,\"overTemp\":%s,\"tempFault\":%s,"
    "\"uptime\":%lu}",
    IGN_NAMES[car.ign], toupper(GEAR_CHARS[car.gear]), IND_NAMES[car.ind],
    JB(car.headlights), JB(car.horn), JB(car.locked),
    JB(car.cruise), car.cruiseTarget, car.speedKmh, car.odometerM, car.battV, car.motorTempC,
    car.frontCm, car.rearCm, car.throttleOut, car.brakeLevel, car.steerOut, car.powerLimit,
    JB(car.aeb), JB(car.failsafe), JB(car.battLow), JB(car.battCrit), JB(car.overTemp), JB(car.tempFault),
    (unsigned long)(millis() / 1000));
}

// ============================================================================
//  WEB DASHBOARD
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Car Control</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#0f1115;color:#e6e6e6;user-select:none;-webkit-user-select:none;touch-action:manipulation}
.wrap{max-width:720px;margin:auto;padding:12px}
.row{display:flex;gap:8px;flex-wrap:wrap;margin:8px 0}
.card{background:#181b22;border-radius:12px;padding:10px 12px;flex:1;min-width:120px}
.big{font-size:40px;font-weight:700}
.mid{font-size:22px;font-weight:600}
.lbl{font-size:12px;color:#8a90a0;text-transform:uppercase;letter-spacing:.05em;margin-top:6px}
button{background:#252a35;color:#e6e6e6;border:1px solid #333a48;border-radius:10px;padding:12px 10px;font-size:16px;flex:1;cursor:pointer}
button.on{background:#2f6fed;border-color:#2f6fed}
.pedal{height:110px;font-size:22px;font-weight:700}
#gas.on{background:#1f9d55;border-color:#1f9d55}#brk.on{background:#d64545;border-color:#d64545}
.ok{color:#3ecf8e}.warn{color:#f5a623}.bad{color:#ff5a5a}
input[type=range]{width:100%;height:36px}
#log{font-family:monospace;font-size:12px;max-height:170px;overflow:auto;white-space:pre}
.flags span{display:inline-block;padding:3px 8px;border-radius:6px;background:#252a35;margin:2px;font-size:12px}
.flags span.act{background:#d64545;color:#fff}
#msg{min-height:20px;margin:4px 0}
</style></head><body><div class="wrap">
<div class="row">
 <div class="card"><div class="lbl">Speed km/h</div><div class="big" id="spd">0.0</div></div>
 <div class="card"><div class="lbl">Gear</div><div class="big" id="gr">P</div></div>
 <div class="card"><div class="lbl">Battery</div><div class="mid" id="bat">--</div><div class="lbl">Motor <span id="tmp">--</span> &deg;C</div></div>
</div>
<div class="row">
 <div class="card"><div class="lbl">Front</div><div class="mid" id="fr">--</div></div>
 <div class="card"><div class="lbl">Rear</div><div class="mid" id="rr">--</div></div>
 <div class="card"><div class="lbl">Odometer</div><div class="mid" id="odo">--</div></div>
</div>
<div class="flags" id="flags"></div>
<div id="msg" class="warn"></div>
<div class="lbl">Ignition</div>
<div class="row"><button data-ign="off">OFF</button><button data-ign="acc">ACC</button><button data-ign="on">ON</button></div>
<div class="lbl">Gear</div>
<div class="row"><button data-g="P">P</button><button data-g="R">R</button><button data-g="N">N</button><button data-g="D">D</button></div>
<div class="lbl">Steering <span id="stv">0</span></div>
<input type="range" id="steer" min="-100" max="100" value="0">
<div class="lbl">Throttle power <span id="pwv">60</span>%</div>
<input type="range" id="power" min="10" max="100" value="60">
<div class="row"><button class="pedal" id="brk">BRAKE</button><button class="pedal" id="gas">GAS</button></div>
<div class="row"><button id="indL">&#9664; Left</button><button id="haz">Hazard</button><button id="indR">Right &#9654;</button></div>
<div class="row"><button id="head">Lights</button><button id="horn">Horn</button><button id="lock">Lock</button><button id="cru">Cruise</button></div>
<div class="lbl">Output: <span id="out">--</span></div>
<div class="lbl">Event log</div><div class="card" id="log"></div>
<div class="lbl">Keys: W/&uarr; gas &middot; S/&darr;/Space brake &middot; A D / &larr; &rarr; steer &middot; H horn</div>
</div>
<script>
const $=id=>document.getElementById(id);
let gas=false,brk=false,keySteer=0,busy=false,st={};
function flash(t){$('msg').textContent=t;clearTimeout(flash.t);flash.t=setTimeout(()=>$('msg').textContent='',3000)}
function handle(j){if(j.error)flash(j.error);if(j.status)render(j.status)}
function q(p){return fetch('/cmd?'+p).then(r=>r.json()).then(handle).catch(()=>flash('Connection error'))}
function drive(){
 if(busy)return;busy=true;
 const s=keySteer!==0?keySteer:+$('steer').value;
 const t=gas?+$('power').value:0, b=brk?100:0;
 fetch(`/cmd?throttle=${t}&brake=${b}&steer=${s}`).then(r=>r.json()).then(j=>{if(j.status)render(j.status)})
  .catch(()=>{}).finally(()=>busy=false);
}
setInterval(drive,100);
function render(s){
 st=s;
 $('spd').textContent=s.speed.toFixed(1);
 $('gr').textContent=s.gear;
 $('bat').textContent=s.batt.toFixed(2)+' V';
 $('bat').className='mid '+(s.battCrit?'bad':s.battLow?'warn':'ok');
 $('tmp').textContent=s.tempFault?'ERR':s.temp.toFixed(0);
 $('fr').textContent=s.front>=400?'clear':s.front.toFixed(0)+' cm';
 $('rr').textContent=s.rear>=400?'clear':s.rear.toFixed(0)+' cm';
 $('odo').textContent=(s.odo/1000).toFixed(3)+' km';
 $('out').textContent=`throttle ${s.thr.toFixed(0)}% · brake ${s.brake.toFixed(0)}% · steer ${s.str.toFixed(0)} · limit ${s.limit.toFixed(0)}%`;
 document.querySelectorAll('[data-ign]').forEach(b=>b.classList.toggle('on',b.dataset.ign===s.ign));
 document.querySelectorAll('[data-g]').forEach(b=>b.classList.toggle('on',b.dataset.g===s.gear));
 $('indL').classList.toggle('on',s.ind==='left');$('indR').classList.toggle('on',s.ind==='right');
 $('haz').classList.toggle('on',s.ind==='hazard');$('head').classList.toggle('on',s.head);
 $('lock').textContent=s.locked?'Locked':'Unlocked';$('lock').classList.toggle('on',s.locked);
 $('cru').textContent=s.cruise?'Cruise '+s.cruiseT.toFixed(0):'Cruise';$('cru').classList.toggle('on',s.cruise);
 const f=[['AEB',s.aeb],['FAILSAFE',s.failsafe],['LOW BATT',s.battLow],['CRIT BATT',s.battCrit],['MOTOR HOT',s.overTemp],['TEMP SENSOR',s.tempFault]];
 $('flags').innerHTML=f.map(([n,a])=>`<span class="${a?'act':''}">${n}</span>`).join('');
}
function hold(el,on,off){
 el.addEventListener('pointerdown',e=>{e.preventDefault();el.setPointerCapture(e.pointerId);on();el.classList.add('on')});
 ['pointerup','pointercancel'].forEach(ev=>el.addEventListener(ev,()=>{off();el.classList.remove('on')}));
}
hold($('gas'),()=>gas=true,()=>gas=false);
hold($('brk'),()=>brk=true,()=>brk=false);
hold($('horn'),()=>q('horn=1'),()=>q('horn=0'));
const sl=$('steer');
sl.addEventListener('input',()=>$('stv').textContent=sl.value);
['pointerup','touchend','mouseup'].forEach(ev=>sl.addEventListener(ev,()=>{sl.value=0;$('stv').textContent=0}));
$('power').addEventListener('input',()=>$('pwv').textContent=$('power').value);
document.querySelectorAll('[data-ign]').forEach(b=>b.onclick=()=>q('ign='+b.dataset.ign));
document.querySelectorAll('[data-g]').forEach(b=>b.onclick=()=>q('gear='+b.dataset.g));
$('indL').onclick=()=>q('ind='+(st.ind==='left'?'off':'left'));
$('indR').onclick=()=>q('ind='+(st.ind==='right'?'off':'right'));
$('haz').onclick=()=>q('ind='+(st.ind==='hazard'?'off':'hazard'));
$('head').onclick=()=>q('head='+(st.head?0:1));
$('lock').onclick=()=>q('lock='+(st.locked?0:1));
$('cru').onclick=()=>q('cruise='+(st.cruise?0:1));
addEventListener('keydown',e=>{
 const k=e.key.toLowerCase();
 if(k.startsWith('arrow')||k===' ')e.preventDefault();
 if(e.repeat)return;
 if(k==='w'||k==='arrowup')gas=true;
 if(k==='s'||k==='arrowdown'||k===' ')brk=true;
 if(k==='a'||k==='arrowleft')keySteer=-70;
 if(k==='d'||k==='arrowright')keySteer=70;
 if(k==='h')q('horn=1');
});
addEventListener('keyup',e=>{
 const k=e.key.toLowerCase();
 if(k==='w'||k==='arrowup')gas=false;
 if(k==='s'||k==='arrowdown'||k===' ')brk=false;
 if((k==='a'||k==='arrowleft')&&keySteer<0)keySteer=0;
 if((k==='d'||k==='arrowright')&&keySteer>0)keySteer=0;
 if(k==='h')q('horn=0');
});
function pollLog(){fetch('/log').then(r=>r.text()).then(t=>$('log').textContent=t||'(empty)').catch(()=>{})}
setInterval(pollLog,2000);pollLog();
</script></body></html>
)rawliteral";

void handleCmd() {
  touchLink();
  const char* err = nullptr;
  for (int i = 0; i < server.args(); i++) {
    const char* e = applyKV(server.argName(i), server.arg(i));
    if (e && !err) err = e;
  }
  char st[720];
  buildStatus(st, sizeof(st));
  String out = "{\"ok\":";
  out += err ? "false" : "true";
  if (err) { out += ",\"error\":\""; out += err; out += "\""; }
  out += ",\"status\":";
  out += st;
  out += "}";
  server.send(err ? 409 : 200, "application/json", out);
}

void handleStatus() {
  char st[720];
  buildStatus(st, sizeof(st));
  server.send(200, "application/json", st);
}

// ============================================================================
//  SERIAL COMMAND LINE
// ============================================================================
void printHelp() {
  Serial.println(F(
    "\nCommands:\n"
    "  ign off|acc|on        gear p|r|n|d\n"
    "  t <0-100>  throttle   b <0-100>  brake   s <-100..100>  steer\n"
    "  head on|off           horn on|off        lock on|off\n"
    "  ind off|left|right|hazard\n"
    "  cruise on|off|<kmh>   trim <-200..200 us>\n"
    "  status                log                help\n"));
}

void runSerialLine(String line) {
  line.trim();
  touchLink();
  int sp = line.indexOf(' ');
  String k = sp < 0 ? line : line.substring(0, sp);
  String v = sp < 0 ? String("") : line.substring(sp + 1);
  k.toLowerCase();

  if (k == "help")        printHelp();
  else if (k == "status") { char b[720]; buildStatus(b, sizeof(b)); Serial.println(b); }
  else if (k == "log")    Serial.print(logText());
  else {
    const char* e = applyKV(k, v);
    Serial.println(e ? e : "ok");
  }
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) runSerialLine(line);
      line = "";
    } else if (line.length() < 64) {
      line += c;
    }
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  const uint8_t outputs[] = { PIN_MOTOR_IN1, PIN_MOTOR_IN2, PIN_HEADLIGHT, PIN_BRAKE_LIGHT,
                              PIN_IND_LEFT, PIN_IND_RIGHT, PIN_REVERSE, PIN_HORN,
                              PIN_DOOR_LOCK, PIN_FRONT_TRIG, PIN_REAR_TRIG };
  for (uint8_t p : outputs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(PIN_FRONT_ECHO, INPUT);
  pinMode(PIN_REAR_ECHO, INPUT);

  ledcAttach(PIN_MOTOR_PWM, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
  ledcAttach(PIN_STEER_SERVO, SERVO_FREQ, SERVO_BITS);
  ledcWrite(PIN_MOTOR_PWM, 0);
  writeServo(0);

  pinMode(PIN_WHEEL, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_WHEEL), onWheelPulse, FALLING);

  analogReadResolution(12);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", []() { server.send(200, "text/html", INDEX_HTML); });
  server.on("/cmd", handleCmd);
  server.on("/status", handleStatus);
  server.on("/log", []() { server.send(200, "text/plain", logText()); });
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();

  car.lastCmdMs = tCtrl = tSlow = millis();
  logEvent("Boot - AP %s @ %s", AP_SSID, WiFi.softAPIP().toString().c_str());
  printHelp();
}

void loop() {
  uint32_t now = millis();

  server.handleClient();
  handleSerial();
  updateSonar(now);

  if (now - tSlow >= 200) {                      // 5 Hz: speed, battery, temp
    float dt = (now - tSlow) / 1000.0f;
    tSlow = now;
    updateSpeed(dt);
    updateBattery();
    updateTemperature();
  }

  if (now - tCtrl >= 20) {                       // 50 Hz: control & outputs
    float dt = fminf((now - tCtrl) / 1000.0f, 0.1f);
    tCtrl = now;
    controlStep(dt, now);
    applyMotor();
    updateSteering(dt);
    updateLightsAndHorn(now);
  }
}
