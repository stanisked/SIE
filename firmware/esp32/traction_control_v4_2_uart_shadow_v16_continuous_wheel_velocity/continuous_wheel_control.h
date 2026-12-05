#pragma once

#include <math.h>
#include <stdint.h>

#include "wheel_encoder_telemetry.h"

// A single count per speed window is not evidence of sustained motion.
inline bool velocitySmoothRecoveryNeedsEffort(float target_mps, float measured_mps,
                                              float quantum_mps, float remaining_proof_m,
                                              uint64_t remaining_ms) {
  return quantum_mps > 0.f && target_mps - measured_mps > quantum_mps &&
      (measured_mps <= quantum_mps ||
       measured_mps * (remaining_ms * 0.001f) < remaining_proof_m);
}

// Reuse only the fraction of previously needed effort supported by
// the fresh deficit, after reserving one encoder count for quantization.
inline int velocitySmoothRememberedEffort(int rolling_pwm, int saved_pwm,
                                         float target, float measured, float quantum) {
  if (saved_pwm <= rolling_pwm || target - measured <= quantum) return rolling_pwm;
  const float fraction = (target - measured - quantum) / (target - quantum);
  return rolling_pwm + static_cast<int>((saved_pwm - rolling_pwm) * fminf(1.f, fraction));
}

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
  static constexpr uint32_t MAX_WHEEL_RATE_TICKS_S = 600;
  static constexpr unsigned RATE_WINDOW_SAMPLES = 5;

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

  struct FaultWheelSnapshot {
    const char *traction = "IDLE";
    bool recovering = false;
    int last_drive_pwm = 0;
    float filtered_mps = 0.f;
    uint64_t no_progress_ms = 0;
  };
  struct FaultSnapshot {
    uint64_t device_ms = 0;
    FaultWheelSnapshot right, left;
  };

  struct TractionTraceWheel {
    int32_t launch_ticks;
    float filtered_mps;  // Positive along the requested wheel direction.
    uint8_t traction;    // IDLE, STARTING, RUNNING, COASTING in enum order.
    bool recovering;
    bool filtered_valid;
  };

  struct TractionTraceState {
    TractionTraceWheel right, left;
    float path_error_m;
    bool sync_active;
  };

  TractionTraceState tractionTraceState() const {
    return {
      {right_.launch_progress, right_.loaded_rate_mps, static_cast<uint8_t>(right_.traction),
        right_.recovering, right_.loaded_rate_valid},
      {left_.launch_progress, left_.loaded_rate_mps, static_cast<uint8_t>(left_.traction),
        left_.recovering, left_.loaded_rate_valid},
      path_error_m_, mode_ == Mode::ARMED && loaded_ && !direct_pwm_ &&
        sync_tracking_ && right_.target != 0 && left_.target != 0
    };
  }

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
    int turn_leading_pwm;  // Historical leading-wheel pivot effort (165).
    float forward_reference_mps, turn_reference_mps;
    float kp, ki, integral_limit, coast_margin_mps;
    float sync_gain, maximum_sync_mps, sync_pwm_per_m;
    int maximum_sync_pwm;
    uint32_t rate_window_ms, stall_timeout_ms;
    bool adaptive_load = false;
    bool smooth_velocity = false;
  };

  explicit ContinuousWheelControl(const LoadedProfile *profile = nullptr) : loaded_(profile) {}

  Mode mode() const { return mode_; }
  uint32_t epoch() const { return epoch_; }
  uint32_t sequence() const { return sequence_; }
  uint64_t deadline() const { return deadline_; }
  const char *reason() const { return reason_; }
  const char *targetRefusal() const { return target_refusal_; }
  const char *faultWheel() const { return fault_wheel_; }
  const char *blockedReason() const { return blocked_reason_; }
  uint32_t blockedEpoch() const { return blocked_epoch_; }
  const FaultSnapshot &faultSnapshot() const { return fault_snapshot_; }
  struct DirectionEvidence {
    WheelOutput applied;
    bool mixed = false;
    int32_t ticks = 0;
  };
  const DirectionEvidence &rightDirectionEvidence() const { return right_direction_fault_; }
  const DirectionEvidence &leftDirectionEvidence() const { return left_direction_fault_; }

  // Called after actual pin writes, including asynchronous target/STOP writes.
  void noteAppliedOutputs(const Output &applied, bool sample_boundary = false) {
    observeOutput(right_interval_, applied.right);
    observeOutput(left_interval_, applied.left);
    if (sample_boundary) right_interval_.mixed = left_interval_.mixed = false;
  }

  int32_t rightTarget() const { return direct_pwm_ ? 0 : right_.target; }
  int32_t leftTarget() const { return direct_pwm_ ? 0 : left_.target; }
  bool directPwm() const { return direct_pwm_; }
  int32_t rightDirectPwm() const { return direct_pwm_ ? right_.target : 0; }
  int32_t leftDirectPwm() const { return direct_pwm_ ? left_.target : 0; }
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

  bool arm(uint64_t now, uint32_t epoch, uint64_t deadline, bool manual_recovery = false) {
    if (!armReady(now) || !validEpoch(epoch) || !fresh(now, deadline) ||
        (blocked_reason_ && !manual_recovery)) return false;
    // Keep a fresh, settled anchor but discard controller history.
    if (!advanceEpoch()) {
      beginStop(now, "EPOCH_EXHAUSTED", true);
      return false;
    }
    resetRateWindow();
    manual_recovery_ = manual_recovery && loaded_;
    blocked_reason_ = nullptr;
    blocked_epoch_ = 0;
    fault_wheel_ = "NONE";
    mode_ = Mode::ARMED;
    deadline_ = deadline;
    steady_ = 0;
    reason_ = "ARMED";
    return true;
  }

  bool target(uint64_t now, uint32_t epoch, uint32_t seq, uint64_t deadline,
              int32_t right, int32_t left, bool direct = false) {
    expire(now);
    if (mode_ != Mode::ARMED) return rejectTarget("CONTINUOUS_NOT_ARMED");
    if (!validEpoch(epoch)) return rejectTarget("CONTINUOUS_EPOCH_MISMATCH");
    if (!fresh(now, deadline)) return rejectTarget("CONTINUOUS_DEADLINE_INVALID");
    if (seq <= sequence_ || seq == UINT32_MAX) return rejectTarget("CONTINUOUS_SEQUENCE_INVALID");
    if (sequence_ != 0 && direct_pwm_ != direct)
      return rejectTarget("CONTROL_MODE_REQUIRES_STOP");

    if (direct) {
      if (!loaded_ ||
          right < -loaded_->maximum_pwm || right > loaded_->maximum_pwm ||
          left < -loaded_->maximum_pwm || left > loaded_->maximum_pwm)
        return rejectTarget("DIRECT_PWM_OUT_OF_RANGE");
    } else if (!validTarget(right) || !validTarget(left)) {
      return rejectTarget("CONTINUOUS_TARGET_OUT_OF_RANGE");
    }
    if (!recentSample(now)) {
      beginStop(now, "ENCODER_TIMING_INVALID", true);
      return rejectTarget("ENCODER_TIMING_INVALID");
    }
    if (right_.reverses(right) || left_.reverses(left)) {
      beginStop(now, "DIRECTION_CHANGE_REQUIRES_REARM", false);
      return rejectTarget("DIRECTION_CHANGE_REQUIRES_REARM");
    }
    direct_pwm_ = direct;
    sequence_ = seq;
    deadline_ = deadline;
    if (loaded_) {
      const bool neutral = right == 0 && left == 0;
      if (neutral && !neutral_active_) {
        neutral_since_ms_ = now;
        neutral_observing_ = drive_was_applied_;
        neutral_quiet_ = 0;
      }
      if (!neutral) neutral_observing_ = false;
      neutral_active_ = neutral;
    }
    right_.set(right);
    left_.set(left);
    if (right == 0 || left == 0) {
      path_error_m_ = 0.f;
      sync_tracking_ = false;
    }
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
    right_interval_.ticks = dr;
    left_interval_.ticks = dl;
    const auto right_interval = right_interval_;
    const auto left_interval = left_interval_;

    if (mode_ == Mode::ARMED) {
      const bool wrong_r = right_.wrongDirection(dr);
      const bool wrong_l = left_.wrongDirection(dl);
      if (wrong_r || wrong_l) {
        fault_wheel_ = unsafeWheel(wrong_r, wrong_l);
        right_direction_fault_ = right_interval;
        left_direction_fault_ = left_interval;
        beginStop(now, "WHEEL_WRONG_DIRECTION", true);
        return;
      }

      const bool instant_r = exceedsRate(dr, elapsed_us);
      const bool instant_l = exceedsRate(dl, elapsed_us);

      if (instant_r || instant_l) {
        fault_wheel_ = unsafeWheel(instant_r, instant_l);
        beginStop(now, "WHEEL_OVERSPEED_INSTANT", true);
        return;
      }

      rate_window_[rate_cursor_] = {elapsed_us, dr, dl};
      rate_cursor_ = (rate_cursor_ + 1) % RATE_WINDOW_SAMPLES;

      if (rate_count_ < RATE_WINDOW_SAMPLES)
        ++rate_count_;

      if (rate_count_ == RATE_WINDOW_SAMPLES) {
        uint64_t window_us = 0;
        int64_t window_r = 0, window_l = 0;

        for (const auto &entry : rate_window_) {
          window_us += entry.elapsed_us;
          window_r += entry.right_ticks;
          window_l += entry.left_ticks;
        }

        const bool window_unsafe_r =
            exceedsRate(window_r, window_us);
        const bool window_unsafe_l =
            exceedsRate(window_l, window_us);

        if (window_unsafe_r || window_unsafe_l) {
          fault_wheel_ =
              unsafeWheel(window_unsafe_r, window_unsafe_l);
          beginStop(now, "WHEEL_OVERSPEED_WINDOW", true);
          return;
        }
      }
      if (loaded_ && neutral_active_) {
        // Ordinary neutral remains leased and can accept a new same-sign
        // demand. While held, retain the previous powered-stop settle bound.
        output_ = {{PinMode::BRAKE, 0}, {PinMode::BRAKE, 0}};
        if (neutral_observing_) {
          neutral_quiet_ = stationary ? (neutral_quiet_ < QUIET_SAMPLES ? neutral_quiet_ + 1U : neutral_quiet_) : 0U;
          if (now - neutral_since_ms_ >= BRAKE_HOLD_MS && neutral_quiet_ >= QUIET_SAMPLES)
            neutral_observing_ = false;
          else if (now - neutral_since_ms_ >= SETTLE_TIMEOUT_MS)
            beginStop(now, "STOP_SETTLE_TIMEOUT", true);
        }
      } else if (direct_pwm_) updateDirect(now, dr, dl);
      else if (loaded_) updateLoaded(now, elapsed_us, dt, dr, dl);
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
    } else if (mode_ == Mode::BRAKING && now - brake_started_at_ >= BRAKE_HOLD_MS &&
               (!observe_powered_stop_ || steady_ >= QUIET_SAMPLES)) {
      mode_ = Mode::COAST_SETTLING;
      output_ = {};
      steady_ = 0;
    } else if (mode_ == Mode::COAST_SETTLING) {
      if (observe_powered_stop_ && !stationary) {
        const bool single_edge =
            (dl == 0 && (dr == 1 || dr == -1)) ||
            (dr == 0 && (dl == 1 || dl == -1));

        if (single_edge && !brake_release_retry_used_) {
          brake_release_retry_used_ = true;
          brake_started_at_ = now;
          mode_ = Mode::BRAKING;
          steady_ = 0;
          output_ = {{PinMode::BRAKE, 0}, {PinMode::BRAKE, 0}};
        } else {
          beginStop(now, "MOVEMENT_AFTER_BRAKE_RELEASE", true);
        }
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
    bool loaded_rate_valid = false;
    int adaptive_effort_pwm = 0;
    int smooth_pwm = 0;
    bool smooth_valid = false;
    uint64_t adaptive_step_ms = 0;
    uint64_t last_progress_ms = 0;
    int last_drive_pwm = 0;
    bool recovering = false;
    uint64_t recovery_ms = 0;
    int32_t recovery_progress = 0;
    int recovery_pwm = 0;
    int recovery_saved_pwm = 0;
    uint64_t recovery_ramp_ms = 0;
    float recovery_speed_quantum = 0.f;

    bool reverses(int32_t value) const {
      return (value > 0 && direction < 0) || (value < 0 && direction > 0);
    }

    void set(int32_t value) {
      if (value * direction < target * direction) {
        adaptive_effort_pwm = 0;
        if (smooth_valid && target != 0 &&
            value * direction >= 0) {
          smooth_pwm = smooth_pwm *
              (value * direction) / (target * direction);
        }
      }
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
      loaded_rate_valid = false;
      adaptive_effort_pwm = 0;
      smooth_pwm = 0;
      smooth_valid = false;
      adaptive_step_ms = 0;
      last_drive_pwm = 0;
      recovering = false;
      recovery_progress = recovery_pwm = recovery_saved_pwm = 0;
      recovery_speed_quantum = 0.f;
    }

    float desiredMps(const WheelCalibration &cal) const {
      return static_cast<float>(target * direction) * cal.meters_per_tick;
    }

    bool running() const { return traction == Traction::RUNNING; }

    FaultWheelSnapshot snapshot(uint64_t now) const {
      const char *state = "IDLE";
      uint64_t no_progress = 0;
      switch (traction) {
        case Traction::IDLE: break;
        case Traction::STARTING: state = "STARTING"; no_progress = now - launch_ms; break;
        case Traction::RUNNING: state = "RUNNING"; no_progress = now - last_progress_ms; break;
        case Traction::COASTING: state = "COASTING"; no_progress = now - last_progress_ms; break;
      }
      return {state, recovering, direction * last_drive_pwm, loaded_rate_mps, no_progress};
    }

    WheelOutput regulateDirect(
        uint64_t now, int32_t change,
        const WheelCalibration &cal,
        const LoadedProfile &profile,
        const char *&fault) {

      if (target == 0) return {PinMode::BRAKE, 0};

      int32_t progress = change * direction;

      loaded_rate_mps = rate * direction * cal.meters_per_tick;

      if (traction == Traction::IDLE) {
        traction = Traction::STARTING;
        launch_ms = now;
        launch_progress = 0;
        progress = 0;
      }

      if (traction == Traction::STARTING) {
        launch_progress += progress;

        if (launch_progress >= profile.movement_proof_ticks) {
          traction = Traction::RUNNING;
          last_progress_ms = now;
        } else if (now - launch_ms >= profile.start_timeout_ms) {
          fault = "BREAKAWAY_NOT_FOUND";
          return {PinMode::BRAKE, 0};
        }
      }

      if (traction == Traction::RUNNING) {
        if (progress > 0) last_progress_ms = now;

        if (now - last_progress_ms >= profile.stall_timeout_ms) {
          fault = "WHEEL_PROGRESS_MISSING";
          return {PinMode::BRAKE, 0};
        }
      }

      last_drive_pwm = target * direction;
      return {PinMode::DRIVE, target};
    }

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
        loaded_rate_valid = true;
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
          last_drive_pwm = pwm;
          return {PinMode::DRIVE, direction * pwm};
        }
      }

      const float desired = desiredMps(cal);
      const float target_mps = clamp(desired + correction, 0.f, desired + profile.maximum_sync_mps);
      if (progress > 0) last_progress_ms = now;

      // Recovery stays inside the existing running no-progress deadline.
      // Signed motion must prove a real recovery; new CVELs and Coast cannot
      // reset the attempt or postpone the deadline. The original launch budget
      // also bounds the recovery if isolated encoder edges keep arriving.
      if (recovering) {
        recovery_progress += progress;
        if (recovery_progress >= profile.movement_proof_ticks) {
          recovering = false;
          integral = 0.f;
        } else if (now - recovery_ms >= profile.start_timeout_ms ||
                   now - last_progress_ms >= profile.stall_timeout_ms) {
          fault = "WHEEL_PROGRESS_MISSING";
          return {PinMode::BRAKE, 0};
        }
      }
      if (!recovering && traction == Traction::RUNNING &&
          now - last_progress_ms >= profile.stall_timeout_ms) {
        fault = "WHEEL_PROGRESS_MISSING";
        return {PinMode::BRAKE, 0};
      }
      // Reuse the loaded profile's per-wheel rolling PWM while drive is requested.
      // Overspeed below still removes drive entirely when necessary.
      const int rolling_pwm = cal.rolling_min_pwm < profile.maximum_pwm
          ? cal.rolling_min_pwm : profile.maximum_pwm;
      if (profile.smooth_velocity && !recovering) {
        if (!smooth_valid) {
          smooth_pwm = last_drive_pwm;
          smooth_valid = true;
        }

        if (speed_update && loaded_rate_valid) {
          const float error = target_mps - loaded_rate_mps;
          const float quantum = cal.meters_per_tick / speed_dt;

          if (fabsf(error) > quantum) {
            const float max_step = profile.ramp_step_pwm *
                fmaxf(1.f, static_cast<float>(
                    profile.rate_window_ms) / profile.ramp_step_ms);

            const int step = static_cast<int>(
                clamp(profile.kp * fabsf(error),
                      profile.ramp_step_pwm, max_step) + 0.5f);

            const int next = smooth_pwm +
                (error > 0.f ? step : -step);

            smooth_pwm = static_cast<int>(
                clamp(next, rolling_pwm, profile.maximum_pwm));
          }
        }
      }

      // An intentionally coasting wheel is not a stalled powered wheel.
      // Overspeed always has priority over requesting more traction.
      const bool at_rolling_floor = profile.smooth_velocity && !recovering &&
          smooth_pwm <= rolling_pwm;
      // At minimum effort the actuator can only add torque or coast. Cut
      // drive at the target rather than using the overspeed margin as a bias.
      const float coast_limit = target_mps + (at_rolling_floor ? 0.f : profile.coast_margin_mps);
      if (target_mps == 0.f || loaded_rate_mps > coast_limit) {
        if (speed_update) integral *= 0.8f;
        adaptive_effort_pwm = 0;
        if (recovering && recovery_pwm > recovery_saved_pwm) recovery_saved_pwm = recovery_pwm;
        traction = Traction::COASTING;
        recovery_speed_quantum = 0.f;
        return {};
      }
      if (traction == Traction::COASTING && profile.smooth_velocity) {
        // A held estimate cannot justify reversing a coast decision after
        // a command or synchronization update. One encoder count separates
        // cutoff from re-entry. Zero feedback still allows restart.
        if (!speed_update) return {};
        const float quantum = cal.meters_per_tick / speed_dt;
        const float resume_limit = fmaxf(0.f, coast_limit - quantum);
        if (loaded_rate_mps > resume_limit) return {};
      }
      if (traction == Traction::COASTING && recovering &&
          profile.smooth_velocity && loaded_rate_mps > 0.f) {
        // Resume rolling effort after overspeed without restarting recovery
        // or resetting its progress and deadline.
        recovery_pwm = static_cast<int>(clamp(smooth_pwm, rolling_pwm, recovery_pwm));
        recovery_ramp_ms = now;
      }
      if (traction == Traction::COASTING && !recovering) {
        if (loaded_rate_mps <= 0.f) {
          resetTraction();
          launch_ms = now;
          integral = 0.f;
          traction = Traction::STARTING;
          last_drive_pwm = turn ? profile.turn_start_pwm : profile.start_pwm;
          return {PinMode::DRIVE, direction * last_drive_pwm};
        }
        last_progress_ms = now;
      }
      traction = Traction::RUNNING;
      if (!recovering && loaded_rate_mps <= 0.f &&
          now - last_progress_ms >= profile.rate_window_ms) {
        adaptive_effort_pwm = 0;
        smooth_valid = false;
        recovering = true;
        recovery_ms = recovery_ramp_ms = now;
        recovery_progress = 0;
        recovery_speed_quantum = 0.f;
        recovery_saved_pwm = 0;
        const int start = turn ? profile.turn_start_pwm : profile.start_pwm;
        recovery_pwm = last_drive_pwm > start ? last_drive_pwm : start;
      }
      if (recovering) {
        // A fresh speed window authorizes bounded ramp steps until the
        // next window. Keep the existing independent progress deadlines.
        if (speed_update) recovery_speed_quantum = cal.meters_per_tick / speed_dt;
        const bool ramp_needed = profile.smooth_velocity
            ? velocitySmoothRecoveryNeedsEffort(
                target_mps, loaded_rate_mps, recovery_speed_quantum,
                (profile.movement_proof_ticks - recovery_progress) * cal.meters_per_tick,
                profile.start_timeout_ms - (now - recovery_ms))
            : now - last_progress_ms >= profile.rate_window_ms;
        if (profile.smooth_velocity && speed_update && ramp_needed && recovery_saved_pwm > 0) {
          const int remembered = velocitySmoothRememberedEffort(
              rolling_pwm, recovery_saved_pwm, target_mps, loaded_rate_mps, recovery_speed_quantum);
          if (remembered > recovery_pwm) recovery_pwm = remembered;
        }
        if (ramp_needed && now - recovery_ramp_ms >= profile.ramp_step_ms) {
          const int next = recovery_pwm + profile.ramp_step_pwm;
          recovery_pwm = next < profile.maximum_pwm ? next : profile.maximum_pwm;
          recovery_ramp_ms = now;
        }
        last_drive_pwm = recovery_pwm;
        return {PinMode::DRIVE, direction * last_drive_pwm};
      }
      if (profile.smooth_velocity) {
        if (!smooth_valid) {
          smooth_pwm = last_drive_pwm;
          smooth_valid = true;
        }

        last_drive_pwm = smooth_pwm < rolling_pwm ? rolling_pwm : smooth_pwm;
        return {PinMode::DRIVE, direction * last_drive_pwm};
      }

      const float error = target_mps - loaded_rate_mps;
      if (speed_update) {
        integral = clamp(integral + error * speed_dt, -profile.integral_limit, profile.integral_limit);
      }
      const float reference = turn ? profile.turn_reference_mps : profile.forward_reference_mps;
      const float baseline = cal.rolling_min_pwm + (cal.loaded_sustain_pwm - cal.rolling_min_pwm) *
          clamp(target_mps / reference, 0.f, 1.f);
      float floor = turn ? profile.turn_sustain_pwm : cal.loaded_sustain_pwm;
      if (turn && correction < 0.f && loaded_rate_mps > target_mps) {
        // Historical 180 -> 165 leading-side reduction, scaled by the
        // requested-path lag instead of a fixed two-count turn endpoint.
        floor -= (profile.turn_sustain_pwm - profile.turn_leading_pwm) *
            clamp(-correction / profile.maximum_sync_mps, 0.f, 1.f);
      }
      const float demand = baseline + profile.kp * error + profile.ki * integral;
      // Preserve the legacy order: establish sustain first, then add lag
      // compensation. Otherwise the floor silently absorbs the boost.
      const float sustained = fmaxf(demand, floor);
      const int nominal_pwm = static_cast<int>(
          clamp(sustained + boost, 0.f, profile.maximum_pwm) + 0.5f);

      if (profile.adaptive_load && loaded_rate_valid) {
        const int headroom = profile.maximum_pwm - nominal_pwm;

        if (adaptive_effort_pwm > headroom)
          adaptive_effort_pwm = headroom;

        if (now - adaptive_step_ms >= profile.ramp_step_ms) {
          adaptive_step_ms = now;

          if (error > profile.coast_margin_mps) {
            adaptive_effort_pwm += profile.ramp_step_pwm;
            if (adaptive_effort_pwm > headroom)
              adaptive_effort_pwm = headroom;
          } else if (error < 0.f) {
            adaptive_effort_pwm -= profile.ramp_step_pwm;
            if (adaptive_effort_pwm < 0)
              adaptive_effort_pwm = 0;
          }
        }
      }

      last_drive_pwm = nominal_pwm +
          (profile.adaptive_load ? adaptive_effort_pwm : 0);
      return {PinMode::DRIVE, direction * last_drive_pwm};
    }
  };

  void updateDirect(uint64_t now, int32_t dr, int32_t dl) {
    const auto &profile = *loaded_;
    const char *right_fault = nullptr;
    const char *left_fault = nullptr;

    output_.right = right_.regulateDirect(
        now, dr, profile.right, profile, right_fault);
    output_.left = left_.regulateDirect(
        now, dl, profile.left, profile, left_fault);

    if (right_fault || left_fault) {
      fault_wheel_ = right_fault && left_fault
          ? "BOTH" : right_fault ? "RIGHT" : "LEFT";
      stopForProgress(now, right_fault ? right_fault : left_fault);
    }
  }

  void updateLoaded(uint64_t now, uint32_t elapsed_us, float dt, int32_t dr, int32_t dl) {
    const auto &profile = *loaded_;
    const bool turn = right_.target * left_.target <= 0 && (right_.target || left_.target);
    if (right_.running() && left_.running()) sync_tracking_ = true;
    if (sync_tracking_ && right_.target && left_.target) {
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
    const char *right_fault = nullptr, *left_fault = nullptr;
    output_.right = right_.regulateLoaded(now, elapsed_us, dr, profile.right, profile, turn,
                                         correction, path_error_m_ > 0.f ? boost : 0, right_fault);
    output_.left = left_.regulateLoaded(now, elapsed_us, dl, profile.left, profile, turn,
                                       -correction, path_error_m_ < 0.f ? boost : 0, left_fault);
    if ((right_fault || left_fault) && drive_was_applied_) {
      fault_wheel_ = right_fault && left_fault ? "BOTH" : right_fault ? "RIGHT" : "LEFT";
      stopForProgress(now, right_fault ? right_fault : left_fault);
    }
  }

  // Only loaded manual control opts in. These two callers report signed
  // progress failures after their existing start/run protection expires.
  void stopForProgress(uint64_t now, const char *reason) {
    if (!manual_recovery_) {
      beginStop(now, reason, true);
      return;
    }
    fault_snapshot_ = {now, right_.snapshot(now), left_.snapshot(now)};
    if (beginStop(now, reason, false)) {
      blocked_reason_ = reason;
      blocked_epoch_ = epoch_;
    }
  }

  static void observeOutput(DirectionEvidence &interval, const WheelOutput &next) {
    interval.mixed |= interval.applied.mode != next.mode ||
        (next.mode == PinMode::DRIVE && (interval.applied.pwm < 0) != (next.pwm < 0));
    interval.applied = next;
  }

  DirectionEvidence right_interval_, left_interval_;
  DirectionEvidence right_direction_fault_, left_direction_fault_;

  struct RateWindowEntry {
    uint32_t elapsed_us = 0;
    int32_t right_ticks = 0;
    int32_t left_ticks = 0;
  };

  static bool exceedsRate(int64_t ticks, uint64_t elapsed_us) {
    // One encoder-count quantization allowance.
    // Integer comparison avoids floating-point threshold jitter.
    const uint64_t magnitude =
        static_cast<uint64_t>(ticks < 0 ? -ticks : ticks);

    return magnitude * 1000000ULL >
        MAX_WHEEL_RATE_TICKS_S * elapsed_us + 1000000ULL;
  }

  static const char *unsafeWheel(bool right, bool left) {
    return right && left ? "BOTH" : right ? "RIGHT" : "LEFT";
  }

  void resetRateWindow() {
    rate_cursor_ = 0;
    rate_count_ = 0;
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
    if (fault) fault_snapshot_ = {now, right_.snapshot(now), left_.snapshot(now)};
    const bool rotated = advanceEpoch();
    const bool already_observing = observe_powered_stop_ &&
        (mode_ == Mode::BRAKING || mode_ == Mode::COAST_SETTLING);
    if (!already_observing) {
      brake_release_retry_used_ = false;
      brake_started_at_ = now;
    } else if (mode_ == Mode::COAST_SETTLING) {
      brake_started_at_ = now;
    }

    observe_powered_stop_ = already_observing || drive_was_applied_;
    drive_was_applied_ = false;
    mode_ = fault || !rotated ? Mode::FAULT : Mode::BRAKING;
    reason_ = rotated ? reason : "EPOCH_EXHAUSTED";
    right_.set(0);
    left_.set(0);
    right_.direction = left_.direction = 0;
    output_ = {{PinMode::BRAKE, 0}, {PinMode::BRAKE, 0}};
    path_error_m_ = 0.f;
    sync_tracking_ = false;
    resetRateWindow();
    direct_pwm_ = false;
    neutral_active_ = neutral_observing_ = false;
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
  bool direct_pwm_ = false;
  bool manual_recovery_ = false;
  const char *blocked_reason_ = nullptr;
  uint32_t blocked_epoch_ = 0;
  RateWindowEntry rate_window_[RATE_WINDOW_SAMPLES]{};
  unsigned rate_cursor_ = 0;
  unsigned rate_count_ = 0;
  Wheel right_;
  Wheel left_;
  Output output_;
  uint32_t epoch_ = 1;
  uint32_t sequence_ = 0;
  uint64_t deadline_ = 0;
  uint64_t stopped_at_ = 0;
  uint64_t brake_started_at_ = 0;
  bool brake_release_retry_used_ = false;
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
  bool sync_tracking_ = false;
  const char *fault_wheel_ = "NONE";
  FaultSnapshot fault_snapshot_;
  bool neutral_active_ = false, neutral_observing_ = false;
  uint64_t neutral_since_ms_ = 0;
  unsigned neutral_quiet_ = 0;
  const char *reason_ = "UNCLAIMED";
  const char *target_refusal_ = nullptr;
};
