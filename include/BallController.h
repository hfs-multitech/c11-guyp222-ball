// Control logic only (no Arduino/hardware calls), so it can also run on a PC.
#pragma once
#include <math.h>
#include <stdint.h>

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

struct Config {
  // Target and PID. Units: cm, seconds, servo degrees.
  float setpoint = 20.0f;
  float kp = 0.8f;
  float ki = 0.0f;
  float kd = 0.5f;
  float integralLimit = 50.0f;    // cm*s
  float derivativeAlpha = 0.5f;   // 1 = no filtering
  bool invert = false;

  // Servo, degrees
  float servoCenter = 81.0f;    // measured: beam is level here
  float servoMin = 60.0f;
  float servoMax = 120.0f;
  float maxDeviation = 8.0f;
  float manualAngle = 81.0f;

  // Sensor
  float minDistance = 3.0f;
  float maxDistance = 150.0f;
  float distanceOffset = 0.0f;
  float distanceScale = 1.0f;
  float filterAlpha = 0.6f;       // 1 = no filtering
  int medianWindow = 3;           // 1..9, rejects single bad echoes
  int measurementInterval = 40;   // ms

  void sanitize() {
    kp = clampf(kp, 0, 50);
    ki = clampf(ki, 0, 10);
    kd = clampf(kd, 0, 20);
    integralLimit = clampf(integralLimit, 0, 300);
    derivativeAlpha = clampf(derivativeAlpha, 0.05f, 1);

    servoMin = clampf(servoMin, 0, 180);
    servoMax = clampf(servoMax, 0, 180);
    if (servoMin > servoMax) { float t = servoMin; servoMin = servoMax; servoMax = t; }
    servoCenter = clampf(servoCenter, servoMin, servoMax);
    manualAngle = clampf(manualAngle, servoMin, servoMax);
    maxDeviation = clampf(maxDeviation, 0, 90);

    minDistance = clampf(minDistance, 2, 200);
    maxDistance = clampf(maxDistance, 2, 200);
    if (minDistance > maxDistance) { float t = minDistance; minDistance = maxDistance; maxDistance = t; }
    setpoint = clampf(setpoint, minDistance, maxDistance);
    distanceOffset = clampf(distanceOffset, -30, 30);
    distanceScale = clampf(distanceScale, 0.5f, 1.5f);
    filterAlpha = clampf(filterAlpha, 0.05f, 1);
    if (medianWindow < 1) medianWindow = 1;
    if (medianWindow > 9) medianWindow = 9;
    if (measurementInterval < 25) measurementInterval = 25;
    if (measurementInterval > 1000) measurementInterval = 1000;
  }
};

// Median (removes spikes) followed by a light EMA (removes jitter).
class DistanceFilter {
 public:
  void reset() { count_ = next_ = 0; }

  float update(float raw, int window, float alpha) {
    if (count_ == 0) ema_ = raw;
    samples_[next_] = raw;
    next_ = (next_ + 1) % kMax;
    if (count_ < kMax) count_++;

    int n = window < count_ ? window : count_;
    float sorted[kMax];
    for (int i = 0; i < n; i++) {
      float v = samples_[(next_ - 1 - i + 2 * kMax) % kMax];
      int j = i;
      while (j > 0 && sorted[j - 1] > v) { sorted[j] = sorted[j - 1]; j--; }
      sorted[j] = v;
    }
    ema_ += alpha * (sorted[n / 2] - ema_);
    return ema_;
  }

 private:
  static const int kMax = 9;
  float samples_[kMax];
  float ema_ = 0;
  int count_ = 0, next_ = 0;
};

// Bang-bang: only looks at which side of the target the ball is on and always
// tilts by the same amount. No output in between.
inline float bangBangAngle(const Config &c, float distance, float tilt) {
  float side = c.setpoint > distance ? 1.0f : -1.0f;
  if (c.invert) side = -side;
  tilt = clampf(tilt, 0, c.maxDeviation);
  return clampf(c.servoCenter + side * tilt, c.servoMin, c.servoMax);
}

// Joystick 2: every push of the stick moves the beam by one step, and it stays
// there. The stick must come back to the middle before the next step.
struct StepJoystick {
  float tilt = 0;     // degrees from the balanced angle
  bool ready = true;  // the stick was in the middle since the last step

  // stick: -1 (left) .. 1 (right)
  float update(float stick, float step, float maxTilt) {
    if (ready && fabsf(stick) > 0.6f) {
      tilt = clampf(tilt + (stick > 0 ? step : -step), -maxTilt, maxTilt);
      ready = false;
    }
    if (fabsf(stick) < 0.3f) ready = true;
    return tilt;
  }
};

class PidController {
 public:
  float error = 0, output = 0;

  void reset() {
    integral_ = velocity_ = output = 0;
    first_ = true;
  }

  // dt: seconds since the previous *valid* measurement. Returns servo degrees.
  float update(const Config &c, float distance, float dt) {
    error = c.setpoint - distance;

    // Derivative of the measurement, not of the error: moving the setpoint
    // does not kick the servo.
    if (first_) {
      velocity_ = 0;
      first_ = false;
    } else if (dt > 0) {
      velocity_ += c.derivativeAlpha * ((distance - last_) / dt - velocity_);
    }
    last_ = distance;

    float nextIntegral = clampf(integral_ + error * dt, -c.integralLimit, c.integralLimit);
    float wanted = c.kp * error + c.ki * nextIntegral - c.kd * velocity_;
    float sign = c.invert ? -1.0f : 1.0f;

    // The real travel available on each side of center.
    float lo = fmaxf(-c.maxDeviation, c.servoMin - c.servoCenter);
    float hi = fminf(c.maxDeviation, c.servoMax - c.servoCenter);
    output = clampf(sign * wanted, lo, hi);

    // Anti-windup: while saturated, integrate only if it helps to leave saturation.
    bool saturated = output != sign * wanted;
    if (!saturated || error * wanted < 0) integral_ = nextIntegral;

    return c.servoCenter + output;
  }

 private:
  float integral_ = 0, velocity_ = 0, last_ = 0;
  bool first_ = true;
};
