// Ball balance: HC-SR04 measures the ball, a PID tilts the beam with a servo.
// Talks JSON lines over USB serial (115200) with the HTML dashboard.
#include <Arduino.h>
#include <ESP32Servo.h>
#include <Preferences.h>

#include "AutoCalibrator.h"
#include "BallController.h"

// ---------- Wiring ----------
constexpr uint8_t TRIG_PIN = 5;
constexpr uint8_t ECHO_PIN = 18;  // HC-SR04 ECHO is 5V: use a divider to 3.3V!
constexpr uint8_t SERVO_PIN = 33;

constexpr int SERVO_US_MIN = 500;   // pulse at 0 degrees
constexpr int SERVO_US_MAX = 2500;  // pulse at 180 degrees

constexpr uint32_t TELEMETRY_MS = 100;
constexpr uint32_t BALL_LOST_MS = 250;  // no valid echo this long -> level the beam

// ---------- State ----------
enum class Mode { Idle, Manual, Pid, Calibrating };

Config cfg;
Mode mode = Mode::Idle;
Servo servo;
Preferences prefs;
DistanceFilter distanceFilter;
PidController pid;
AutoCalibrator calibrator;
uint32_t calibrationStartMs = 0;

float servoAngle = 90;
float rawDistance = -1;
float distanceCm = -1;
bool sensorOk = false;
uint32_t lastValidUs = 0;

// ---------- Servo ----------
void setServo(float angle) {
  servoAngle = clampf(angle, cfg.servoMin, cfg.servoMax);
  servo.writeMicroseconds(
      lroundf(SERVO_US_MIN + servoAngle * (SERVO_US_MAX - SERVO_US_MIN) / 180.0f));
}

void setMode(Mode next) {
  if (next != mode) pid.reset();
  mode = next;
  if (mode == Mode::Manual) setServo(cfg.manualAngle);
  if (mode == Mode::Idle) setServo(cfg.servoCenter);
}

// ---------- Ultrasonic sensor (interrupt based, never blocks the loop) ----------
volatile uint32_t echoStartUs = 0;
volatile uint32_t echoWidthUs = 0;
volatile bool echoStarted = false;
volatile bool echoDone = false;

void IRAM_ATTR onEcho() {
  uint32_t now = micros();
  if (digitalRead(ECHO_PIN)) {
    echoStartUs = now;
    echoStarted = true;
  } else if (echoStarted && !echoDone) {
    echoWidthUs = now - echoStartUs;
    echoDone = true;
  }
}

void triggerSensor() {
  if (digitalRead(ECHO_PIN)) return;  // previous ping has not timed out yet
  echoStarted = false;
  echoDone = false;
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
}

void updateCalibration(bool valid);

void onValidDistance(float cm) {
  uint32_t now = micros();
  float dt = (now - lastValidUs) / 1e6f;
  if (!sensorOk) {  // ball is back: do not mix in old samples
    distanceFilter.reset();
    pid.reset();
    dt = 0;
  }
  lastValidUs = now;
  sensorOk = true;
  distanceCm = distanceFilter.update(
      cm, mode == Mode::Calibrating ? max(cfg.medianWindow, 5) : cfg.medianWindow, cfg.filterAlpha);
  if (mode == Mode::Pid) setServo(pid.update(cfg, distanceCm, dt));
  if (mode == Mode::Calibrating) updateCalibration(true);
}

void updateSensor() {
  static uint32_t lastTriggerMs = 0;

  if (echoDone) {
    uint32_t width = echoWidthUs;
    echoDone = false;
    echoStarted = false;
    float cm = width * 0.0343f / 2.0f * cfg.distanceScale + cfg.distanceOffset;
    bool valid = cm >= cfg.minDistance && cm <= cfg.maxDistance;
    rawDistance = valid ? cm : -1;
    if (valid) onValidDistance(cm);
  }

  if (sensorOk && micros() - lastValidUs > BALL_LOST_MS * 1000UL + cfg.measurementInterval * 1000UL) {
    sensorOk = false;
    rawDistance = distanceCm = -1;
    if (mode == Mode::Pid) setServo(cfg.servoCenter);
  }

  if (millis() - lastTriggerMs >= (uint32_t)cfg.measurementInterval) {
    lastTriggerMs = millis();
    triggerSensor();
  }
}

// ---------- JSON in ----------
// Minimal parser for the flat one-line objects the dashboard sends.
// Returns the start of the value of `key`, or nullptr.
const char *findValue(const char *json, const char *key) {
  char token[32];
  snprintf(token, sizeof(token), "\"%s\"", key);
  const char *p = strstr(json, token);
  if (!p) return nullptr;
  p += strlen(token);
  while (*p == ' ') p++;
  if (*p != ':') return nullptr;
  p++;
  while (*p == ' ') p++;
  return p;
}

// A missing or invalid value (null, NaN, text) leaves the target unchanged.
void readValue(const char *json, const char *key, float &target) {
  const char *p = findValue(json, key);
  if (!p) return;
  char *end;
  float v = strtof(p, &end);
  if (end != p && isfinite(v)) target = v;
}

void readValue(const char *json, const char *key, int &target) {
  float v = target;
  readValue(json, key, v);
  target = lroundf(clampf(v, -100000, 100000));
}

void readValue(const char *json, const char *key, bool &target) {
  const char *p = findValue(json, key);
  if (!p) return;
  if (!strncmp(p, "true", 4)) target = true;
  else if (!strncmp(p, "false", 5)) target = false;
}

bool isType(const char *json, const char *type) {
  const char *p = findValue(json, "type");
  size_t n = strlen(type);
  return p && *p == '"' && !strncmp(p + 1, type, n) && p[n + 1] == '"';
}

// ---------- JSON out ----------
const char *boolText(bool b) { return b ? "true" : "false"; }

void sendAck(bool ok, const char *message) {
  Serial.printf("{\"type\":\"ack\",\"ok\":%s,\"message\":\"%s\"}\n", boolText(ok), message);
}

void sendConfig() {
  Serial.printf(
      "{\"type\":\"config\",\"setpoint\":%.2f,\"kp\":%.4f,\"ki\":%.4f,\"kd\":%.4f,"
      "\"integralLimit\":%.1f,\"derivativeAlpha\":%.3f,\"invert\":%s,",
      cfg.setpoint, cfg.kp, cfg.ki, cfg.kd, cfg.integralLimit, cfg.derivativeAlpha,
      boolText(cfg.invert));
  Serial.printf(
      "\"servoCenter\":%.1f,\"servoMin\":%.1f,\"servoMax\":%.1f,\"maxDeviation\":%.1f,"
      "\"manualAngle\":%.1f,",
      cfg.servoCenter, cfg.servoMin, cfg.servoMax, cfg.maxDeviation, cfg.manualAngle);
  Serial.printf(
      "\"minDistance\":%.1f,\"maxDistance\":%.1f,\"distanceOffset\":%.2f,"
      "\"distanceScale\":%.4f,\"filterAlpha\":%.3f,\"averageWindow\":%d,"
      "\"measurementInterval\":%d,\"pidEnabled\":%s,\"manualMode\":%s}\n",
      cfg.minDistance, cfg.maxDistance, cfg.distanceOffset, cfg.distanceScale,
      cfg.filterAlpha, cfg.medianWindow, cfg.measurementInterval,
      boolText(mode == Mode::Pid), boolText(mode == Mode::Manual));
}

void sendTelemetry() {
  Serial.printf(
      "{\"type\":\"telemetry\",\"distance\":%.2f,\"rawDistance\":%.2f,\"setpoint\":%.2f,"
      "\"angle\":%.1f,\"error\":%.2f,\"output\":%.2f,\"sensorOk\":%s,"
      "\"pidEnabled\":%s,\"manualMode\":%s,\"calibrating\":%s}\n",
      distanceCm, rawDistance, cfg.setpoint, servoAngle,
      sensorOk ? cfg.setpoint - distanceCm : 0.0f, pid.output, boolText(sensorOk),
      boolText(mode == Mode::Pid), boolText(mode == Mode::Manual),
      boolText(mode == Mode::Calibrating));
}

// ---------- Saved settings ----------
void loadConfig() {
  Config saved;
  prefs.begin("ball", false);
  // The size check drops settings saved by a firmware with another layout.
  if (prefs.getBytesLength("cfg") == sizeof(saved) &&
      prefs.getBytes("cfg", &saved, sizeof(saved)) == sizeof(saved)) {
    cfg = saved;
    cfg.sanitize();
  }
}

// ---------- Auto calibration ----------
void startCalibration() {
  setMode(Mode::Calibrating);
  calibrationStartMs = millis();
  calibrator.start(cfg);
  setServo(calibrator.angle);
}

void updateCalibration(bool valid) {
  int before = calibrator.windows;
  calibrator.update((millis() - calibrationStartMs) / 1000.0f, valid, distanceCm);
  if (calibrator.windows > before) {
    Serial.printf("{\"type\":\"calwindow\",\"n\":%d,\"ok\":%s,\"rms\":%.2f,\"gain\":%.2f,"
                  "\"level\":%.2f,\"delay\":%.2f,\"near\":%.1f,\"far\":%.1f}\n",
                  calibrator.windows, boolText(calibrator.windowOk), calibrator.windowRms,
                  calibrator.windowGain, calibrator.windowLevel, calibrator.windowDelay,
                  calibrator.nearEnd, calibrator.farEnd);
  }
  if (calibrator.state == AutoCalibrator::Running) {
    setServo(calibrator.angle);
    return;
  }
  bool ok = calibrator.state == AutoCalibrator::Done;
  if (ok) calibrator.apply(cfg);
  setMode(ok ? Mode::Pid : Mode::Idle);  // on success start balancing right away
  sendConfig();                          // the dashboard shows the new values
  sendAck(ok, calibrator.message);
}

// ---------- Commands ----------
void applyConfig(const char *json) {
  Config next = cfg;
  readValue(json, "setpoint", next.setpoint);
  readValue(json, "kp", next.kp);
  readValue(json, "ki", next.ki);
  readValue(json, "kd", next.kd);
  readValue(json, "integralLimit", next.integralLimit);
  readValue(json, "derivativeAlpha", next.derivativeAlpha);
  readValue(json, "invert", next.invert);
  readValue(json, "servoCenter", next.servoCenter);
  readValue(json, "servoMin", next.servoMin);
  readValue(json, "servoMax", next.servoMax);
  readValue(json, "maxDeviation", next.maxDeviation);
  readValue(json, "manualAngle", next.manualAngle);
  readValue(json, "minDistance", next.minDistance);
  readValue(json, "maxDistance", next.maxDistance);
  readValue(json, "distanceOffset", next.distanceOffset);
  readValue(json, "distanceScale", next.distanceScale);
  readValue(json, "filterAlpha", next.filterAlpha);
  readValue(json, "averageWindow", next.medianWindow);
  readValue(json, "measurementInterval", next.measurementInterval);
  next.sanitize();

  bool restartPid = next.invert != cfg.invert || next.ki != cfg.ki;
  cfg = next;
  if (restartPid) pid.reset();

  bool manual = mode == Mode::Manual;
  bool pidOn = mode == Mode::Pid;
  readValue(json, "manualMode", manual);
  readValue(json, "pidEnabled", pidOn);
  setMode(manual ? Mode::Manual : pidOn ? Mode::Pid : Mode::Idle);
}

void handleCommand(const char *json, size_t length) {
  // A line cut in the middle must never be half applied.
  if (json[0] != '{' || json[length - 1] != '}') {
    sendAck(false, "incomplete command");
    return;
  }

  if (isType(json, "stop")) {
    setMode(Mode::Idle);
    sendAck(true, "stopped");
  } else if (isType(json, "config")) {
    applyConfig(json);
    sendAck(true, "config applied");
  } else if (isType(json, "calibrate")) {
    startCalibration();
    sendAck(true, "calibrating");
  } else if (isType(json, "get")) {
    sendConfig();
  } else if (isType(json, "save")) {
    bool ok = prefs.putBytes("cfg", &cfg, sizeof(cfg)) == sizeof(cfg);
    sendAck(ok, ok ? "saved" : "save failed");
  } else {
    sendAck(false, "unknown command");
  }
}

void updateSerial() {
  static char line[1024];
  static size_t length = 0;
  static bool overflow = false;

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') {
      if (length < sizeof(line) - 1) line[length++] = ch;
      else overflow = true;
      continue;
    }
    line[length] = '\0';
    if (overflow) sendAck(false, "command too long");
    else if (length > 0) handleCommand(line, length);
    length = 0;
    overflow = false;
  }
}

// ---------- Arduino ----------
void setup() {
  // A full config packet is larger than the default 256 byte buffer.
  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(2048);
  Serial.begin(115200);

  loadConfig();

  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, SERVO_US_MIN, SERVO_US_MAX);
  // Must come after attach(), which resets it to 10 bits (~1.8 degree steps).
  servo.setTimerWidth(16);
  setServo(cfg.servoCenter);

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), onEcho, CHANGE);

  Serial.println("{\"ready\":true}");
  sendConfig();  // PID always starts switched off
}

void loop() {
  static uint32_t lastTelemetryMs = 0;

  updateSerial();
  updateSensor();
  if (mode == Mode::Calibrating && !sensorOk) updateCalibration(false);

  if (millis() - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = millis();
    sendTelemetry();
  }
}
