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
  static constexpr int MOTOR_OFF_MAX_PWM = 160;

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

  struct WheelCalibration {
    float meters_per_tick;
    int rolling_min_pwm;
    int loaded_sustain_pwm;
  };

  struct LoadedProfile {
    WheelCalibration right, left;
    int start_pwm, turn_start_pwm, maximum_pwm, ramp_step_pwm;
    uint32_t ramp_step_ms, start_timeout_ms;
    int32_t movement_proof_ticks;
    int turn_sustain_pwm;
    float forward_reference_mps, turn_reference_mps;
    float kp, ki, integral_limit, coast_margin_mps;
    float sync_gain, maximum_sync_mps, sync_pwm_per_m;
    int maximum_sync_pwm;
    uint32_t rate_window_ms, stall_timeout_ms;
  };

  explicit ContinuousWheelControl(const LoadedProfile *profile = nullptr) : loaded_(profile) {}

  Mode mode() const { return mode_; }
  uint32_t epoch() const { return epoch_; }
  uint32_t sequence() const { return sequence_; }
  uint64_t deadline() const { return deadline_; }
  const char *reason() const { return reason_; }
  const char *targetRefusal() const { return target_refusal_; }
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
    if (mode_ != Mode::ARMED) return rejectTarget("CONTINUOUS_NOT_ARMED");
    if (!validEpoch(epoch)) return rejectTarget("CONTINUOUS_EPOCH_MISMATCH");
    if (!fresh(now, deadline)) return rejectTarget("CONTINUOUS_DEADLINE_INVALID");
    if (seq <= sequence_ || seq == UINT32_MAX) return rejectTarget("CONTINUOUS_SEQUENCE_INVALID");
    if (!validTarget(right) || !validTarget(left)) return rejectTarget("CONTINUOUS_TARGET_OUT_OF_RANGE");
    if (!recentSample(now)) {
      beginStop(now, "ENCODER_TIMING_INVALID", true);
      return rejectTarget("ENCODER_TIMING_INVALID");
    }
    if (right_.reverses(right) || left_.reverses(left)) {
      beginStop(now, "DIRECTION_CHANGE_REQUIRES_REARM", false);
      return rejectTarget("DIRECTION_CHANGE_REQUIRES_REARM");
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
    const auto elapsed_us = static_cast<uint32_t>(sample->monotonicUs - sample_us_);
    const float dt = elapsed_us * 0.000001f;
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
      if (loaded_) updateLoaded(now, elapsed_us, dt, dr, dl);
      else {
        output_ = {right_.regulate(dt, dr), left_.regulate(dt, dl)};
        if (drive_was_applied_ && (right_.stalled() || left_.stalled())) {
          beginStop(now, "WHEEL_PROGRESS_MISSING", true);
        }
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
    enum class Traction { IDLE, STARTING, RUNNING, COASTING };
    int32_t target = 0;
    int direction = 0;
    float rate = 0.f;
    float integral = 0.f;
    float no_progress = 0.f;
    Traction traction = Traction::IDLE;
    uint64_t launch_ms = 0;
    int32_t launch_progress = 0;
    uint32_t window_us = 0;
    int32_t window_ticks = 0;
    float loaded_rate_mps = 0.f;
    uint64_t last_progress_ms = 0;

    bool reverses(int32_t value) const {
      return (value > 0 && direction < 0) || (value < 0 && direction > 0);
    }

    void set(int32_t value) {
      target = value;
      if (value) direction = value > 0 ? 1 : -1;
      else {
        integral = no_progress = 0.f;
        resetTraction();
      }
    }

    bool wrongDirection(int32_t change) const {
      return (target > 0 && change < -1) || (target < 0 && change > 1);
    }

    WheelOutput regulate(float dt, int32_t change) {
      if (target == 0) return {PinMode::BRAKE, 0};
      const float error = static_cast<float>(target * direction) - rate * direction;
      const float next = clamp(integral + 2.0f * error * dt, 0.f, MOTOR_OFF_MAX_PWM);
      const float demand = 0.35f * error + next;
      // Do not wind up against an over-speed or saturated drive.
      if ((demand >= 0.f && demand <= MOTOR_OFF_MAX_PWM) ||
          (demand > MOTOR_OFF_MAX_PWM && error < 0.f) || (demand < 0.f && error > 0.f)) integral = next;
      const int pwm = static_cast<int>(clamp(0.35f * error + integral, 0.f, MOTOR_OFF_MAX_PWM) + 0.5f);
      no_progress = (pwm >= 90 && change * direction <= 0) ? no_progress + dt : 0.f;
      return pwm != 0 ? WheelOutput{PinMode::DRIVE, direction * pwm} : WheelOutput{PinMode::COAST, 0};
    }

    bool stalled() const { return no_progress >= 0.30f; }

    void resetTraction() {
      traction = Traction::IDLE;
      launch_progress = window_ticks = 0;
      window_us = 0;
      loaded_rate_mps = 0.f;
    }

    float desiredMps(const WheelCalibration &cal) const {
      return static_cast<float>(target * direction) * cal.meters_per_tick;
    }

    bool running() const { return traction == Traction::RUNNING; }

    WheelOutput regulateLoaded(uint64_t now, uint32_t elapsed_us, int32_t change, const WheelCalibration &cal,
                               const LoadedProfile &profile, bool turn, float correction, int boost,
                               const char *&fault) {
      if (target == 0) return {PinMode::BRAKE, 0};
      const int32_t progress = change * direction;
      if (traction == Traction::IDLE) {
        launch_ms = now;
        traction = Traction::STARTING;
        change = 0;  // The interval before first drive is not breakaway evidence.
      }
      window_us += elapsed_us;
      window_ticks += change * direction;
      const bool speed_update = window_us >= profile.rate_window_ms * 1000U;
      const float speed_dt = window_us * 0.000001f;
      if (speed_update) {
        loaded_rate_mps = window_ticks * cal.meters_per_tick / speed_dt;
        window_ticks = 0;
        window_us = 0;
      }
      if (traction == Traction::STARTING) {
        launch_progress += change * direction;
        if (launch_progress >= profile.movement_proof_ticks) {
          traction = Traction::RUNNING;
          last_progress_ms = now;
        } else {
          const uint64_t elapsed = now - launch_ms;
          if (elapsed >= profile.start_timeout_ms) {
            fault = "BREAKAWAY_NOT_FOUND";
            return {PinMode::BRAKE, 0};
          }
          const int start = turn ? profile.turn_start_pwm : profile.start_pwm;
          const int ramp = start + static_cast<int>(elapsed / profile.ramp_step_ms) * profile.ramp_step_pwm;
          const int pwm = ramp < profile.maximum_pwm ? ramp : profile.maximum_pwm;
          return {PinMode::DRIVE, direction * pwm};
        }
      }

      // The legacy running floor is useful only when driving. Coast is
      // intentionally honored in velocity mode when the wheel runs fast.
      const float desired = desiredMps(cal);
      const float target_mps = clamp(desired + correction, 0.f, desired + profile.maximum_sync_mps);
      if (target_mps == 0.f || loaded_rate_mps > target_mps + profile.coast_margin_mps) {
        if (speed_update) integral *= 0.8f;
        traction = Traction::COASTING;
        return {};
      }
      if (traction == Traction::COASTING) {
        if (loaded_rate_mps <= 0.f) {
          // A controller-requested coast may stop the wheel on this cart.
          // Use the ordinary elapsed-time-limited start, not a higher gain.
          resetTraction();
          launch_ms = now;
          integral = 0.f;
          traction = Traction::STARTING;
          return {PinMode::DRIVE, direction * (turn ? profile.turn_start_pwm : profile.start_pwm)};
        }
        traction = Traction::RUNNING;
        last_progress_ms = now;
      }
      if (progress > 0) last_progress_ms = now;
      if (now - last_progress_ms >= profile.stall_timeout_ms) {
        fault = "WHEEL_PROGRESS_MISSING";
        return {PinMode::BRAKE, 0};
      }
      const float error = target_mps - loaded_rate_mps;
      if (speed_update) {
        integral = clamp(integral + error * speed_dt, -profile.integral_limit, profile.integral_limit);
      }
      const float reference = turn ? profile.turn_reference_mps : profile.forward_reference_mps;
      const float baseline = cal.rolling_min_pwm + (cal.loaded_sustain_pwm - cal.rolling_min_pwm) *
          clamp(target_mps / reference, 0.f, 1.f);
      const int floor = turn ? profile.turn_sustain_pwm : cal.loaded_sustain_pwm;
      const float demand = baseline + profile.kp * error + profile.ki * integral + boost;
      const int pwm = static_cast<int>(clamp(demand, floor, profile.maximum_pwm) + 0.5f);
      return {PinMode::DRIVE, direction * pwm};
    }
  };

  void updateLoaded(uint64_t now, uint32_t elapsed_us, float dt, int32_t dr, int32_t dl) {
    const auto &profile = *loaded_;
    const bool turn = right_.target * left_.target < 0;
    if (right_.running() && left_.running()) {
      // Compare lag along the commanded wheel paths, including unequal
      // steering requests and opposite wheel directions for a pivot.
      const float right_lag = right_.desiredMps(profile.right) * dt -
          dr * right_.direction * profile.right.meters_per_tick;
      const float left_lag = left_.desiredMps(profile.left) * dt -
          dl * left_.direction * profile.left.meters_per_tick;
      const float useful_error = fmaxf(profile.maximum_sync_mps / profile.sync_gain,
                                      profile.maximum_sync_pwm / profile.sync_pwm_per_m);
      path_error_m_ = clamp(path_error_m_ + right_lag - left_lag, -useful_error, useful_error);
    } else {
      path_error_m_ = 0.f;
    }
    const float correction = clamp(profile.sync_gain * path_error_m_,
                                   -profile.maximum_sync_mps, profile.maximum_sync_mps);
    const int boost = static_cast<int>(clamp(fabsf(path_error_m_) * profile.sync_pwm_per_m,
                                            0.f, profile.maximum_sync_pwm) + 0.5f);
    const char *fault = nullptr;
    output_.right = right_.regulateLoaded(now, elapsed_us, dr, profile.right, profile, turn,
                                         correction, path_error_m_ > 0.f ? boost : 0, fault);
    output_.left = left_.regulateLoaded(now, elapsed_us, dl, profile.left, profile, turn,
                                       -correction, path_error_m_ < 0.f ? boost : 0, fault);
    if (fault && drive_was_applied_) beginStop(now, fault, true);
  }

  bool rejectTarget(const char *reason) {
    target_refusal_ = reason;
    return false;
  }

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
    path_error_m_ = 0.f;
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
  const LoadedProfile *loaded_;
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
  float path_error_m_ = 0.f;
  const char *reason_ = "UNCLAIMED";
  const char *target_refusal_ = nullptr;
};
