// Finds the level angle, the direction and the PID gains by moving the ball.
//  1. Tilt one way, then the other, until the ball rests at each end. This gives
//     the direction and the usable part of the beam.
//  2. Roll the ball back and forth around the middle and fit the model
//       acceleration = gain * (angle - levelAngle) - damping * velocity
//  3. Compute PID gains from the fitted gain and delay.
// No Arduino calls, so it can also run on a PC.
#pragma once
#include "BallController.h"

class AutoCalibrator {
 public:
  enum State { Running, Done, Failed };

  State state = Failed;
  const char *message = "";
  float angle = 90;  // what the servo should do now

  // Results
  float level = 90, gain = 0, delay = 0;
  float nearEnd = 0, farEnd = 0;  // where the ball stopped, cm

  // Last measured window, for diagnostics. windows counts all of them.
  int windows = 0;
  bool windowOk = false;
  float windowRms = 0, windowGain = 0, windowLevel = 0, windowDelay = 0;

  void start(const Config &c) {
    cfg_ = c;
    state = Running;
    message = "";
    level = c.servoCenter;
    amplitude_ = clampf(c.maxDeviation, 3, 8);
    sweep_ = fminf(amplitude_, 5);  // gentle, the ball hits the end stops
    nearEnd = farEnd = 0;
    lastValid_ = lastSample_ = 0;
    n_ = fits_ = windows = rejected_ = pinnedCount_ = 0;
    beginTiltA(0);
  }

  // Call for every valid distance, and regularly without one (valid = false).
  // t: seconds since start().
  void update(float t, bool valid, float x) {
    if (state != Running) return;
    if (t > kTimeout) return finishAtTimeout();
    if (!valid) {
      if (t - lastValid_ > 10) return fail("cal_no_ball");
      // At the near end the ball can be too close for the sensor to see.
      if (phase_ != Fit && t - lastValid_ > 1.5f && t - phaseStart_ > 1.5f)
        endReached(t, cfg_.minDistance);
      else if (phase_ == Fit && t - lastValid_ > 2) beginTiltA(t);
      return;
    }
    if (!haveX_) {
      haveX_ = true;
      last_ = x;
      velocity_ = 0;
    } else if (t > lastSample_) {
      velocity_ += 0.5f * ((x - last_) / (t - lastSample_) - velocity_);
    }
    if (t - lastSample_ > 0.3f) n_ = 0;  // gap: do not fit across it
    last_ = x;
    lastSample_ = lastValid_ = t;

    if (phase_ != Fit) {
      // Resting = stayed within 0.7 cm for 0.8 s.
      if (!haveRest_ || fabsf(x - restX_) > 0.7f) {
        haveRest_ = true;
        restX_ = x;
        restStart_ = t;
      }
      if (t - restStart_ > 0.8f && t - phaseStart_ > 1.5f) endReached(t, x);
      else if (t - phaseStart_ > 6) beginTiltA(t);
    } else {
      fitStep(t, x);
    }
  }

  // Copies the results into a configuration.
  void apply(Config &c) const {
    c.servoCenter = level;
    c.invert = sign_ < 0;
    // Bandwidth: as fast as the measured delay allows, within a gentle range.
    float w = clampf(0.45f / (delay + 0.05f), 1.2f, 2.5f);
    c.kp = w * w / gain;
    c.kd = 2 * 0.9f * w / gain;
    c.ki = 0.15f * c.kp;
    // A target the ball cannot reach is replaced by the middle of the beam.
    if (c.setpoint < nearEnd + 2 || c.setpoint > farEnd - 2) c.setpoint = (nearEnd + farEnd) / 2;
    c.sanitize();
  }

 private:
  enum Phase { TiltA, TiltB, Fit };
  static constexpr float kTimeout = 75, kWindow = 4, kMinTravel = 6;
  static const int kMaxSamples = 170, kFits = 3, kMaxFits = 12, kParams = 5;

  void fail(const char *why) {
    state = Failed;
    message = why;
    angle = cfg_.servoCenter;
  }

  void tilt(int direction, float degrees) {
    angle = clampf(level + direction * degrees, cfg_.servoMin, cfg_.servoMax);
  }

  void beginTiltA(float t) {
    phase_ = TiltA;
    phaseStart_ = t;
    haveRest_ = false;
    tilt(+1, sweep_);
  }

  void endReached(float t, float x) {
    if (phase_ == TiltA) {
      endA_ = x;
      phase_ = TiltB;
      phaseStart_ = t;
      haveRest_ = false;
      tilt(-1, sweep_);
      return;
    }
    if (fabsf(endA_ - x) < kMinTravel) {  // stuck: try again with a steeper tilt
      sweep_ = fminf(sweep_ + 1.5f, amplitude_);
      beginTiltA(t);
      return;
    }
    sign_ = endA_ > x ? 1 : -1;  // +1: a larger angle increases the distance
    nearEnd = fminf(endA_, x);
    farEnd = fmaxf(endA_, x);
    swingCenter_ = (nearEnd + farEnd) / 2;
    phase_ = Fit;
    phaseStart_ = t;
    n_ = 0;
  }

  void fitStep(float t, float x) {
    // Jump the target every 1.5 s so the ball keeps moving.
    float target = swingCenter_ + ((int)((t - phaseStart_) / 1.5f) % 2 ? 3.0f : -3.0f);
    float wantedVelocity = clampf((target - x) / 0.6f, -20, 20);

    if (t - phaseStart_ > 1) {  // let the first swing settle
      time_[n_] = t;
      pos_[n_] = x;
    }
    tilt(wantedVelocity > velocity_ ? sign_ : -sign_, amplitude_);
    if (t - phaseStart_ > 1) {
      cmd_[n_] = angle;  // active from this sample on
      n_++;
      if (t - time_[0] >= kWindow || n_ == kMaxSamples) {
        finishWindow();
        n_ = 0;
      }
    }
  }

  void finishWindow() {
    if (n_ < 25) return;
    double best = 1e9, bestP[kParams] = {0};
    float bestDelay = 0;
    for (int i = 0; i < n_; i++) use_[i] = true;
    // Pass 2 repeats the fit without the samples that pass 1 could not explain
    // (bad echoes), as long as most of the window remains.
    for (int pass = 0; pass < 2; pass++) {
      best = 1e9;
      for (float d = 0.02f; d < 0.42f; d += 0.04f) {
        double p[kParams];
        double rms = solve(d, p);
        if (rms < best) {
          best = rms;
          bestDelay = d;
          for (int i = 0; i < kParams; i++) bestP[i] = p[i];
        }
      }
      if (pass == 0) {
        if (best > 1e8) break;
        solve(bestDelay, bestP);  // leaves its residuals in residual_
        dropOutliers();
      }
    }

    windows++;
    windowRms = (float)fmin(best, 99);
    windowGain = best < 1e8 ? (float)bestP[2] * sign_ : 0;
    windowLevel = windowGain != 0 ? cfg_.servoCenter + (float)(bestP[3] / bestP[2]) : 0;
    windowDelay = bestDelay;
    // Reject windows where the ball hit an end stop, got stuck or was touched.
    windowOk = best < 0.8 && windowGain > 0.5f && windowGain < 60 &&
               windowLevel > cfg_.servoMin + 1 && windowLevel < cfg_.servoMax - 1 &&
               fabsf(windowLevel - cfg_.servoCenter) < 15;
    if (!windowOk && best < 0.8 && windowGain < -0.5f) {
      // The ball clearly rolls the other way: the first guess was wrong.
      sign_ = -sign_;
      fits_ = 0;
      level = cfg_.servoCenter;
      return;
    }
    if (!windowOk) {
      // Perhaps an end stop is too close: swing around another place.
      static const float kShift[] = {-2, 2, 0};
      // Resting against an end stop also happens when the direction is wrong, so
      // try the other one. A wrong guess is caught by the negative gain above.
      bool pinned = pinnedAtEnd();
      if (pinned) sign_ = -sign_;
      if (!pinned || ++pinnedCount_ % 2 == 0) {
        swingCenter_ = (nearEnd + farEnd) / 2 + kShift[rejected_++ % 3];
      }
      return;
    }

    gains_[fits_] = windowGain;
    levels_[fits_] = windowLevel;
    delays_[fits_] = bestDelay;
    fits_++;
    level = median(levels_);  // the next window swings around the better center

    float g = median(gains_);
    int agree = 0;
    for (int i = 0; i < fits_; i++)
      if (fabsf(gains_[i] - g) < 0.4f * g && fabsf(levels_[i] - level) < 2) agree++;
    if (agree >= kFits && agree * 2 > fits_) finish("calibrated");
    else if (fits_ == kMaxFits) finishAtTimeout();
  }

  // The second half of the window without real movement.
  bool pinnedAtEnd() const {
    float lo = pos_[n_ / 2], hi = lo;
    for (int i = n_ / 2; i < n_; i++) {
      if (!use_[i]) continue;
      lo = fminf(lo, pos_[i]);
      hi = fmaxf(hi, pos_[i]);
    }
    return hi - lo < 1.5f;
  }

  void finish(const char *how) {
    gain = median(gains_);
    level = median(levels_);
    delay = median(delays_);
    state = Done;
    message = how;
    angle = level;
  }

  // Two good windows are still better than guessed gains, but say so.
  void finishAtTimeout() {
    bool similar = fits_ >= 2;
    for (int i = 0; i < fits_; i++)
      if (fabsf(levels_[i] - median(levels_)) > 2.5f) similar = false;
    if (similar) finish("cal_partial");
    else fail(windows ? "cal_no_fit" : "cal_no_motion");
  }

  void dropOutliers() {
    float sorted[kMaxSamples];
    int m = 0;
    for (int i = 0; i < n_; i++) {
      if (residual_[i] < 0) continue;
      int j = m++;
      while (j > 0 && sorted[j - 1] > residual_[i]) { sorted[j] = sorted[j - 1]; j--; }
      sorted[j] = residual_[i];
    }
    if (m < 25) return;
    // Never drop more than 30%: then the model itself does not fit.
    float limit = fmaxf(fmaxf(3 * sorted[m / 2], 0.4f), sorted[m * 7 / 10]);
    for (int i = 0; i < n_; i++) use_[i] = residual_[i] <= limit;
  }

  float median(const float *v) const {
    float sorted[kMaxFits];
    for (int i = 0; i < fits_; i++) {
      int j = i;
      while (j > 0 && sorted[j - 1] > v[i]) { sorted[j] = sorted[j - 1]; j--; }
      sorted[j] = v[i];
    }
    return fits_ % 2 ? sorted[fits_ / 2] : (sorted[fits_ / 2 - 1] + sorted[fits_ / 2]) / 2;
  }

  float commandAt(float t) const {
    int i = 0;
    while (i + 1 < n_ && time_[i + 1] <= t) i++;
    return cmd_[i];
  }

  // Least squares on the integrated model, which needs no differentiation:
  // x = x0 + v0*t + g*II(u) - g*u0*t^2/2 - damping*I(x)
  double solve(float d, double *p) {
    for (int i = 0; i < n_; i++) residual_[i] = -1;
    double a[kParams][kParams + 1] = {{0}};
    for (int pass = 0; pass < 2; pass++) {
      double iu = 0, iiu = 0, ix = 0, se = 0;
      int used = 0;
      int first = 0;
      while (first < n_ && time_[first] - time_[0] < d) first++;
      for (int k = first; k < n_; k++) {
        if (k > first) {
          double prev = time_[k - 1], h = (time_[k] - time_[k - 1]) / 4.0;
          for (int s = 0; s < 4; s++) {
            double u = commandAt((float)(prev + (s + 0.5) * h - d)) - cfg_.servoCenter;
            iiu += iu * h + u * h * h / 2;
            iu += u * h;
          }
          ix += (pos_[k] + pos_[k - 1] - 2 * cfg_.setpoint) / 2 * 4 * h;
        }
        if (!use_[k]) continue;
        double t = time_[k] - time_[first];
        double row[kParams] = {1, t, iiu, -t * t / 2, -ix};
        double y = pos_[k];
        if (pass == 0) {
          for (int i = 0; i < kParams; i++) {
            for (int j = 0; j < kParams; j++) a[i][j] += row[i] * row[j];
            a[i][kParams] += row[i] * y;
          }
        } else {
          double e = y;
          for (int i = 0; i < kParams; i++) e -= row[i] * p[i];
          residual_[k] = (float)fabs(e);
          se += e * e;
          used++;
        }
      }
      if (pass == 1) return used ? sqrt(se / used) : 1e9;

      // Gauss-Jordan elimination with pivoting
      for (int c = 0; c < kParams; c++) {
        int best = c;
        for (int r = c + 1; r < kParams; r++)
          if (fabs(a[r][c]) > fabs(a[best][c])) best = r;
        if (fabs(a[best][c]) < 1e-9) return 1e9;
        for (int j = 0; j <= kParams; j++) {
          double tmp = a[c][j]; a[c][j] = a[best][j]; a[best][j] = tmp;
        }
        for (int r = 0; r < kParams; r++) {
          if (r == c) continue;
          double f = a[r][c] / a[c][c];
          for (int j = c; j <= kParams; j++) a[r][j] -= f * a[c][j];
        }
      }
      for (int i = 0; i < kParams; i++) p[i] = a[i][kParams] / a[i][i];
    }
    return 1e9;
  }

  Config cfg_;
  Phase phase_ = TiltA;
  float amplitude_ = 6, phaseStart_ = 0, lastValid_ = 0, lastSample_ = 0;
  float last_ = 0, velocity_ = 0, endA_ = 0;
  float sweep_ = 5, restX_ = 0, restStart_ = 0;
  bool haveX_ = false, haveRest_ = false;
  int sign_ = 1;
  float time_[kMaxSamples], pos_[kMaxSamples], cmd_[kMaxSamples];
  float residual_[kMaxSamples], swingCenter_ = 20;
  bool use_[kMaxSamples];
  int n_ = 0, fits_ = 0, rejected_ = 0, pinnedCount_ = 0;
  float gains_[kMaxFits], levels_[kMaxFits], delays_[kMaxFits];
};
