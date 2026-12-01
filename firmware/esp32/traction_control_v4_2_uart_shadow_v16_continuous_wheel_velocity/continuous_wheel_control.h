#pragma once

#include <math.h>
#include <stdint.h>

#include "wheel_encoder_telemetry.h"

// The adapter serializes access with one mutex. The scheduler calls tick()
// independently of the UART writer and encoder telemetry sequence.
class ContinuousWheelControl {
 public:
  static constexpr uint32_t PERIOD_MS = 20;
  static constexpr uint32_t LEASE_MS = 250;
  static constexpr uint32_t MAX_SAMPLE_US = 100000;
  static constexpr uint32_t BRAKE_HOLD_MS = 400;
  static constexpr uint32_t SETTLE_TIMEOUT_MS = 1200;
  static constexpr unsigned QUIET_SAMPLES = 3;
  static constexpr int32_t MAX_TARGET_TICKS_S = 300;
  static constexpr int MAX_PWM = 160;

  enum class Mode { LEGACY, BRAKING, COAST_SETTLING, STOPPED, ARMED, FAULT };
  enum class PinMode { COAST, BRAKE, DRIVE };

  struct WheelOutput {
    PinMode mode = PinMode::COAST;
    int pwm = 0;  // Signed only in DRIVE mode.
  };

  struct Output {
    WheelOutput right;
    WheelOutput left;
  };

  Mode mode() const { return mode_; }
  uint32_t epoch() const { return epoch_; }
  uint32_t sequence() const { return sequence_; }
  uint64_t deadline() const { return deadline_; }
  const char *reason() const { return reason_; }
  int32_t rightTarget() const { return right_.target; }
  int32_t leftTarget() const { return left_.target; }
  float rightRate() const { return right_.rate; }
  float leftRate() const { return left_.rate; }
  bool ratesCurrent(uint64_t now) const { return recentSample(now); }
  bool armReady(uint64_t now) const {
    return mode_ == Mode::STOPPED && steady_ >= QUIET_SAMPLES && recentSample(now);
  }
  void noteDriveApplied() { drive_was_applied_ = true; }
  int64_t sampleTimeUs() const { return sample_us_; }
  const Output &output() const { return output_; }

  const char *modeName() const {
    switch (mode_) {
      case Mode::LEGACY: return "LEGACY";
      case Mode::BRAKING: return "BRAKING";
      case Mode::COAST_SETTLING: return "COAST_SETTLING";
      case Mode::STOPPED: return "STOPPED";
      case Mode::ARMED: return "ARMED";
      case Mode::FAULT: return "FAULT";
    }
    return "UNKNOWN";
  }

  static bool fresh(uint64_t now, uint64_t deadline) {
    return deadline > now && deadline - now <= LEASE_MS;
  }

  bool enter(uint64_t now, uint32_t epoch, uint64_t deadline) {
    if (mode_ != Mode::LEGACY || !validEpoch(epoch) || !fresh(now, deadline)) return false;
    beginStop(now, "ENTERED_CONTINUOUS_MODE", false);
    return true;
  }

  bool arm(uint64_t now, uint32_t epoch, uint64_t deadline) {
    if (!armReady(now) || !validEpoch(epoch) || !fresh(now, deadline)) return false;
    // Keep a fresh, settled anchor but discard controller history.
    if (!advanceEpoch()) {
      beginStop(now, "EPOCH_EXHAUSTED", true);
      return false;
    }
    mode_ = Mode::ARMED;
    deadline_ = deadline;
    steady_ = 0;
    reason_ = "ARMED";
    return true;
  }

  bool target(uint64_t now, uint32_t epoch, uint32_t seq, uint64_t deadline,
              int32_t right, int32_t left) {
    expire(now);
    if (mode_ != Mode::ARMED || !validEpoch(epoch) || !fresh(now, deadline) ||
        seq <= sequence_ || seq == UINT32_MAX || !validTarget(right) || !validTarget(left)) return false;
    if (!recentSample(now)) {
      beginStop(now, "ENCODER_TIMING_INVALID", true);
      return false;
    }
    if (right_.reverses(right) || left_.reverses(left)) {
      beginStop(now, "DIRECTION_CHANGE_REQUIRES_REARM", false);
      return false;
    }
    sequence_ = seq;
    deadline_ = deadline;
    right_.set(right);
    left_.set(left);
    // Zero cancels the last requested drive for that wheel immediately.
    if (right == 0) output_.right = {PinMode::BRAKE, 0};
    if (left == 0) output_.left = {PinMode::BRAKE, 0};
    return true;
  }

  void priorityStop(uint64_t now) {
    if (mode_ == Mode::LEGACY) {
      // Invalidate any outstanding continuous-entry grant without taking
      // motor ownership away from the unchanged bounded STOP handler.
      advanceEpoch();
    } else if (mode_ != Mode::FAULT) {
      beginStop(now, "STOP_REQUESTED", false);
    }
  }

  void tick(uint64_t now, const WheelEncoderTotals *sample, bool interlocks_ok = true) {
    if (mode_ == Mode::LEGACY || mode_ == Mode::FAULT) return;
    if (!interlocks_ok) {
      beginStop(now, "LEGACY_INTERLOCK", true);
      return;
    }
    expire(now);
    if (mode_ == Mode::FAULT) return;
    if (sample == nullptr || sample->monotonicUs < 0 ||
        sample->right.overflow || sample->left.overflow) {
      rates_valid_ = false;
      beginStop(now, "ENCODER_SAMPLE_INVALID", true);
      return;
    }
    last_sample_ms_ = now;
    if (!have_anchor_) {
      anchor(*sample);
      return;
    }
    if (sample->monotonicUs <= sample_us_ || sample->monotonicUs - sample_us_ > MAX_SAMPLE_US) {
      rates_valid_ = false;
      beginStop(now, "ENCODER_TIMING_INVALID", true);
      return;
    }
    int32_t dr, dl;
    if (!delta(sample->right.ticks, right_total_, dr) || !delta(sample->left.ticks, left_total_, dl)) {
      rates_valid_ = false;
      if (mode_ == Mode::ARMED || observe_powered_stop_) {
        beginStop(now, "ENCODER_DELTA_OUT_OF_RANGE", true);
      } else {
        anchor(*sample);
        steady_ = 0;
      }
      return;
    }
    const float dt = static_cast<float>(sample->monotonicUs - sample_us_) * 0.000001f;
    anchor(*sample);
    rates_valid_ = true;
    right_.rate = dr / dt;
    left_.rate = dl / dt;
    const bool stationary = dr == 0 && dl == 0;

    if (mode_ == Mode::ARMED) {
      if (fabsf(right_.rate) > 600.f || fabsf(left_.rate) > 600.f ||
          right_.wrongDirection(dr) || left_.wrongDirection(dl)) {
        beginStop(now, "WHEEL_RATE_UNSAFE", true);
        return;
      }
      output_ = {right_.regulate(dt, dr), left_.regulate(dt, dl)};
      if (drive_was_applied_ && (right_.stalled() || left_.stalled())) {
        beginStop(now, "WHEEL_PROGRESS_MISSING", true);
      }
      return;
    }

    // Disarmed rolling updates rates and prevents rearm without requesting Brake.
    steady_ = stationary ? (steady_ < QUIET_SAMPLES ? steady_ + 1U : steady_) : 0U;
    if (mode_ == Mode::STOPPED) return;

    if (observe_powered_stop_ && now - stopped_at_ >= SETTLE_TIMEOUT_MS) {
      beginStop(now, "STOP_SETTLE_TIMEOUT", true);
    } else if (mode_ == Mode::BRAKING && now - stopped_at_ >= BRAKE_HOLD_MS &&
               (!observe_powered_stop_ || steady_ >= QUIET_SAMPLES)) {
      mode_ = Mode::COAST_SETTLING;
      output_ = {};
      steady_ = 0;
    } else if (mode_ == Mode::COAST_SETTLING) {
      if (observe_powered_stop_ && !stationary) {
        beginStop(now, "MOVEMENT_AFTER_BRAKE_RELEASE", true);
      } else if (steady_ >= QUIET_SAMPLES || !observe_powered_stop_) {
        mode_ = Mode::STOPPED;
        observe_powered_stop_ = false;
      }
    }
  }

 private:
  struct Wheel {
    int32_t target = 0;
    int direction = 0;
    float rate = 0.f;
    float integral = 0.f;
    float no_progress = 0.f;

    bool reverses(int32_t value) const {
      return (value > 0 && direction < 0) || (value < 0 && direction > 0);
    }

    void set(int32_t value) {
      target = value;
      if (value) direction = value > 0 ? 1 : -1;
      else integral = no_progress = 0.f;
    }

    bool wrongDirection(int32_t change) const {
      return (target > 0 && change < -1) || (target < 0 && change > 1);
    }

    WheelOutput regulate(float dt, int32_t change) {
      if (target == 0) return {PinMode::BRAKE, 0};
      const float error = static_cast<float>(target * direction) - rate * direction;
      const float next = clamp(integral + 2.0f * error * dt, 0.f, MAX_PWM);
      const float demand = 0.35f * error + next;
      // Do not wind up against an over-speed or saturated drive.
      if ((demand >= 0.f && demand <= MAX_PWM) ||
          (demand > MAX_PWM && error < 0.f) || (demand < 0.f && error > 0.f)) integral = next;
      const int pwm = static_cast<int>(clamp(0.35f * error + integral, 0.f, MAX_PWM) + 0.5f);
      no_progress = (pwm >= 90 && change * direction <= 0) ? no_progress + dt : 0.f;
      return pwm != 0 ? WheelOutput{PinMode::DRIVE, direction * pwm} : WheelOutput{PinMode::COAST, 0};
    }

    bool stalled() const { return no_progress >= 0.30f; }
  };

  static float clamp(float value, float low, float high) {
    return value < low ? low : (value > high ? high : value);
  }

  static bool delta(int64_t current, int64_t previous, int32_t &out) {
    const bool positive = current >= previous;
    const uint64_t hi = static_cast<uint64_t>(positive ? current : previous);
    const uint64_t lo = static_cast<uint64_t>(positive ? previous : current);
    const uint64_t magnitude = hi - lo;
    if (magnitude > 128) return false;
    out = static_cast<int32_t>(magnitude) * (positive ? 1 : -1);
    return true;
  }

  bool recentSample(uint64_t now) const {
    return rates_valid_ && now - last_sample_ms_ <= 2 * PERIOD_MS;
  }

  bool validEpoch(uint32_t value) const {
    return epoch_ == value && value != UINT32_MAX;
  }

  static bool validTarget(int32_t value) {
    return value >= -MAX_TARGET_TICKS_S && value <= MAX_TARGET_TICKS_S;
  }

  bool advanceEpoch() {
    if (epoch_ < UINT32_MAX) ++epoch_;
    sequence_ = 0;
    return epoch_ != UINT32_MAX;
  }

  bool beginStop(uint64_t now, const char *reason, bool fault) {
    const bool rotated = advanceEpoch();
    const bool already_observing = observe_powered_stop_ &&
        (mode_ == Mode::BRAKING || mode_ == Mode::COAST_SETTLING);
    observe_powered_stop_ = already_observing || drive_was_applied_;
    drive_was_applied_ = false;
    mode_ = fault || !rotated ? Mode::FAULT : Mode::BRAKING;
    reason_ = rotated ? reason : "EPOCH_EXHAUSTED";
    right_.set(0);
    left_.set(0);
    right_.direction = left_.direction = 0;
    output_ = {{PinMode::BRAKE, 0}, {PinMode::BRAKE, 0}};
    steady_ = 0;
    if (!already_observing) stopped_at_ = now;
    deadline_ = 0;
    return rotated;
  }

  void expire(uint64_t now) {
    if (mode_ == Mode::ARMED && !fresh(now, deadline_)) {
      beginStop(now, "COMMAND_WATCHDOG", false);
    }
  }

  void anchor(const WheelEncoderTotals &sample) {
    have_anchor_ = true;
    sample_us_ = sample.monotonicUs;
    right_total_ = sample.right.ticks;
    left_total_ = sample.left.ticks;
  }

  Mode mode_ = Mode::LEGACY;
  Wheel right_;
  Wheel left_;
  Output output_;
  uint32_t epoch_ = 1;
  uint32_t sequence_ = 0;
  uint64_t deadline_ = 0;
  uint64_t stopped_at_ = 0;
  uint64_t last_sample_ms_ = 0;
  unsigned steady_ = 0;
  bool have_anchor_ = false;
  bool rates_valid_ = false;
  bool drive_was_applied_ = false;
  bool observe_powered_stop_ = false;
  int64_t sample_us_ = 0;
  int64_t right_total_ = 0;
  int64_t left_total_ = 0;
  const char *reason_ = "UNCLAIMED";
};
