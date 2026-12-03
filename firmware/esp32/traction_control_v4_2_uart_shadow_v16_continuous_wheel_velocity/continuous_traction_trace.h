#pragma once

#include <cstddef>
#include "continuous_wheel_control.h"

// Access is serialized by the existing continuousMutex. No allocation,
// formatting, I/O or additional lock is used by the periodic writer.
template <std::size_t Capacity>
class ContinuousTractionTrace {
  static_assert(Capacity > 0, "Trace must have room for a record");

 public:
  struct Wheel {
    ContinuousWheelControl::TractionTraceWheel state;
    int16_t target_ticks_s;
    int16_t applied_pwm;
    ContinuousWheelControl::PinMode applied_mode;
  };

  struct Record {
    int64_t encoder_us;
    uint64_t applied_us;
    uint32_t epoch;
    uint32_t command_sequence;
    Wheel right, left;
    float path_error_m;
    ContinuousWheelControl::Mode mode;
    bool sync_active;
  };

  void capture(uint64_t applied_us, const ContinuousWheelControl &drive,
               const ContinuousWheelControl::Output &applied) {
    captureState(applied_us, drive, applied, drive.tractionTraceState());
  }

  void captureTick(uint64_t applied_us, const ContinuousWheelControl &drive,
                   const ContinuousWheelControl::Output &applied) {
    const auto state = drive.tractionTraceState();
    if (next_ != 1) {
      const auto &last = records_[(next_ - 2) % Capacity];
      const auto event = [](const ContinuousWheelControl::TractionTraceWheel &current,
                            const Wheel &previous, ContinuousWheelControl::PinMode mode) {
        return current.traction == 1 /* STARTING */ || current.recovering ||
            current.traction != previous.state.traction ||
            current.recovering != previous.state.recovering || mode != previous.applied_mode;
      };
      if (applied_us - last.applied_us < 100000 && drive.mode() == last.mode &&
          state.sync_active == last.sync_active &&
          !event(state.right, last.right, applied.right.mode) &&
          !event(state.left, last.left, applied.left.mode)) return;
    }
    captureState(applied_us, drive, applied, state);
  }

  uint64_t next() const { return next_; }
  uint64_t oldest() const { return next_ > Capacity ? next_ - Capacity : 1; }

  bool read(uint64_t cursor, Record &out) const {
    if (cursor < oldest() || cursor >= next_) return false;
    out = records_[(cursor - 1) % Capacity];
    return true;
  }

 private:
  void captureState(uint64_t applied_us, const ContinuousWheelControl &drive,
                    const ContinuousWheelControl::Output &applied,
                    const ContinuousWheelControl::TractionTraceState &state) {
    records_[(next_ - 1) % Capacity] = {
      drive.sampleTimeUs(), applied_us, drive.epoch(), drive.sequence(),
      {state.right, static_cast<int16_t>(drive.rightTarget()),
        static_cast<int16_t>(applied.right.pwm), applied.right.mode},
      {state.left, static_cast<int16_t>(drive.leftTarget()),
        static_cast<int16_t>(applied.left.pwm), applied.left.mode},
      state.path_error_m, drive.mode(), state.sync_active
    };
    ++next_;
  }

  Record records_[Capacity]{};
  uint64_t next_ = 1;
};
