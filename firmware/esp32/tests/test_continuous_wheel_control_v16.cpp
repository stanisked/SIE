#include <algorithm>
#include <cassert>
#include <cstring>
#include <initializer_list>
#include <iostream>

#include "continuous_wheel_control.h"
#include "continuous_traction_trace.h"

using Drive = ContinuousWheelControl;
using Mode = Drive::Mode;
using Pins = Drive::PinMode;

// Mirrors the installed loaded profile wired from the sketch's legacy values.
constexpr Drive::LoadedProfile loaded{
    {0.000990f, 115, 170}, {0.000994f, 95, 135},
    180, 205, 235, 5, 20, 450, 15, 180, 165, 0.140f, 0.090f,
    100.f, 40.f, 0.2f, 0.025f, 1.5f, 0.025f, 4000.f, 60, 100, 300,
};

struct Rig {
  Drive drive;
  uint64_t now = 100;
  WheelEncoderTotals sample{100000, {}, {}};
  bool powered_output = false;

  explicit Rig(const Drive::LoadedProfile *profile = nullptr) : drive(profile) {}

  void tick(uint32_t delay = 20, int32_t right = 0, int32_t left = 0, bool interlocks = true) {
    now += delay;
    sample.monotonicUs += delay * 1000;
    sample.right.ticks += right;
    sample.left.ticks += left;
    drive.tick(now, &sample, interlocks);
    if (powered_output && (drive.output().right.mode == Pins::DRIVE ||
                           drive.output().left.mode == Pins::DRIVE)) drive.noteDriveApplied();
  }

  void settle() {
    for (unsigned i = 0; i < 24; ++i) tick();
    assert(drive.mode() == Mode::STOPPED);
    assert(drive.output().right.mode == Pins::COAST);
    assert(drive.output().left.mode == Pins::COAST);
  }

  void enter() {
    assert(!drive.arm(now, drive.epoch(), now + 250));
    assert(!drive.enter(now, drive.epoch(), now));
    assert(!drive.enter(now, drive.epoch(), now + 251));
    assert(drive.enter(now, drive.epoch(), now + 250));
    assert(drive.output().right.mode == Pins::BRAKE);
    assert(!drive.arm(now, drive.epoch(), now + 250));
    settle();
  }

  void arm() {
    const auto epoch = drive.epoch();
    assert(drive.arm(now, epoch, now + 250));
    assert(!drive.target(now, epoch, 1, now + 250, 200, 200));
    assert(drive.mode() == Mode::ARMED);
  }

  void targets(int32_t right, int32_t left) {
    assert(drive.target(now, drive.epoch(), drive.sequence() + 1, now + 250, right, left));
  }

  void checkBrake(const char *reason) const {
    assert(std::strcmp(drive.reason(), reason) == 0);
    assert(drive.output().right.mode == Pins::BRAKE);
    assert(drive.output().left.mode == Pins::BRAKE);
    assert(drive.rightTarget() == 0 && drive.leftTarget() == 0);
  }
};

void signed_feedback() {
  Rig rig;
  rig.enter();
  rig.arm();
  rig.targets(200, -120);
  rig.tick(20, 2, -1);
  assert(rig.drive.rightRate() > 99.f && rig.drive.rightRate() < 101.f);
  assert(rig.drive.leftRate() < -49.f && rig.drive.leftRate() > -51.f);
  assert(rig.drive.output().right.pwm > 0);
  assert(rig.drive.output().left.pwm < 0);
  assert(rig.drive.output().right.pwm <= Drive::MOTOR_OFF_MAX_PWM);
  assert(rig.drive.output().left.pwm >= -Drive::MOTOR_OFF_MAX_PWM);
  rig.targets(0, -120);
  assert(rig.drive.output().right.mode == Pins::BRAKE);
  assert(rig.drive.output().left.mode == Pins::DRIVE);
  rig.targets(0, 0);
  assert(rig.drive.output().left.mode == Pins::BRAKE);
  assert(!rig.drive.target(rig.now, rig.drive.epoch(), rig.drive.sequence() + 1, rig.now + 200, -200, 0));
  rig.checkBrake("DIRECTION_CHANGE_REQUIRES_REARM");
}

void priority_and_replay() {
  Rig rig;
  const auto boot_epoch = rig.drive.epoch();
  rig.drive.priorityStop(rig.now);
  assert(rig.drive.mode() == Mode::LEGACY);
  assert(!rig.drive.enter(rig.now, boot_epoch, rig.now + 250));
  rig.enter();
  rig.arm();
  const auto epoch = rig.drive.epoch();
  rig.targets(250, 120);
  rig.tick(20, 2, 1);
  rig.drive.priorityStop(rig.now);
  rig.checkBrake("STOP_REQUESTED");
  assert(rig.drive.rightRate() > 0);  // STOP does not manufacture zero measured speed.
  assert(!rig.drive.target(rig.now, epoch, 2, rig.now + 250, 120, 120));
  rig.settle();
  const auto old_grant = rig.drive.epoch();
  rig.drive.priorityStop(rig.now);
  rig.settle();
  assert(!rig.drive.arm(rig.now, old_grant, rig.now + 250));
  rig.arm();
  assert(!rig.drive.enter(rig.now, rig.drive.epoch(), rig.now + 250));
}

void watchdog_and_wrap() {
  Rig rig;
  rig.now = UINT32_MAX - 600;
  rig.enter();
  rig.arm();
  rig.targets(150, 100);
  const auto epoch = rig.drive.epoch();
  const auto deadline = rig.drive.deadline();
  rig.tick(20, 2, 1);
  assert(rig.drive.mode() == Mode::ARMED);
  assert(!rig.drive.target(rig.now, epoch, 1, rig.now + 250, 1, 1));
  assert(!rig.drive.target(rig.now, epoch, 2, rig.now + 251, 1, 1));
  assert(!rig.drive.target(rig.now, epoch, 2, rig.now - 1, 1, 1));
  assert(!rig.drive.target(rig.now, epoch, UINT32_MAX, rig.now + 250, 1, 1));
  assert(!rig.drive.target(rig.now, epoch, 2, rig.now + 249, 301, 1));
  assert(rig.drive.deadline() == deadline);
  for (int i = 0; i < 11; ++i) rig.tick(20, 2, 1);
  rig.tick(10, 1, 1);
  assert(rig.now == deadline && rig.now > UINT32_MAX);
  rig.checkBrake("COMMAND_WATCHDOG");
  assert(!rig.drive.target(rig.now, epoch, 3, rig.now + 250, 20, 20));

  Rig direct;
  direct.enter();
  direct.arm();
  const auto expires = direct.drive.deadline();
  for (int i = 0; i < 12; ++i) direct.tick();
  direct.now += 10;
  direct.sample.monotonicUs += 10000;
  assert(direct.now == expires);
  assert(!direct.drive.target(expires, direct.drive.epoch(), 1, expires + 100, 50, 50));
  direct.checkBrake("COMMAND_WATCHDOG");
  direct.settle();
  assert(!direct.drive.arm(direct.now + (uint64_t{1} << 32), direct.drive.epoch(), expires + 100));
}

void faults() {
  {
    Rig rig;
    rig.enter();
    rig.arm();
    rig.targets(150, 100);
    rig.tick(20, -3, 0);
    rig.checkBrake("WHEEL_WRONG_DIRECTION");
    rig.drive.priorityStop(rig.now);
    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("WHEEL_WRONG_DIRECTION");
    assert(!rig.drive.arm(rig.now, rig.drive.epoch(), rig.now + 100));
  }
  {
    Rig rig;
    rig.enter();
    assert(!rig.drive.arm(rig.now + 41, rig.drive.epoch(), rig.now + 141));
    rig.arm();
    rig.tick(20, 0, 0, false);
    rig.checkBrake("LEGACY_INTERLOCK");
  }
  {
    Rig rig;
    rig.enter();
    rig.arm();
    rig.tick(101);
    rig.checkBrake("ENCODER_TIMING_INVALID");
    assert(!rig.drive.ratesCurrent(rig.now));
  }
  {
    Rig rig;
    rig.enter();
    rig.arm();
    rig.sample.left.overflow = true;
    rig.tick();
    rig.checkBrake("ENCODER_SAMPLE_INVALID");
  }
  {
    Rig rig;
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    rig.targets(300, 300);
    for (int i = 0; i < 18 && rig.drive.mode() == Mode::ARMED; ++i) {
      rig.targets(300, 300);
      rig.tick();
    }
    rig.checkBrake("WHEEL_PROGRESS_MISSING");
  }
  {
    Rig rig;
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    rig.targets(150, 100);
    rig.tick(20, 2, 1);
    rig.drive.priorityStop(rig.now);
    for (int i = 0; i < 60; ++i) {
      if (i == 30) rig.drive.priorityStop(rig.now);
      rig.tick(20, 1, 1);
    }
    rig.checkBrake("STOP_SETTLE_TIMEOUT");
  }
  {
    Rig rig;
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    rig.targets(150, 100);
    rig.tick(20, 2, 1);
    rig.drive.priorityStop(rig.now);
    for (int i = 0; i < 20; ++i) rig.tick();
    assert(rig.drive.mode() == Mode::COAST_SETTLING);
    rig.tick(20, 2, 0);
    rig.checkBrake("MOVEMENT_AFTER_BRAKE_RELEASE");
  }
}

void disarmed_relocation() {
  Rig rig;
  rig.enter();
  const auto epoch = rig.drive.epoch();
  rig.tick(20, 4, -2);
  assert(rig.drive.mode() == Mode::STOPPED && rig.drive.epoch() == epoch);
  assert(rig.drive.rightRate() > 0 && rig.drive.leftRate() < 0);
  assert(rig.drive.output().right.mode == Pins::COAST);
  assert(!rig.drive.armReady(rig.now));
  assert(!rig.drive.arm(rig.now, epoch, rig.now + 250));
  for (int i = 0; i < 2; ++i) rig.tick();
  assert(!rig.drive.armReady(rig.now));
  rig.tick();
  assert(rig.drive.armReady(rig.now));
  // An implausibly large jump discards the rate anchor while still disarmed.
  rig.tick(20, 129, 1);
  assert(rig.drive.mode() == Mode::STOPPED && !rig.drive.ratesCurrent(rig.now));
  rig.tick();
  rig.tick();
  rig.tick();
  assert(rig.drive.armReady(rig.now));
  rig.arm();
  // Model sizeable requested PWM with no actually applied DRIVE.
  for (int i = 0; i < 60; ++i) {
    rig.targets(200, 150);
    rig.tick();
  }
  assert(rig.drive.mode() == Mode::ARMED && rig.drive.output().right.pwm >= 90);
  rig.drive.priorityStop(rig.now);
  for (int i = 0; i < 80; ++i) rig.tick(20, 2, 2);
  assert(rig.drive.mode() == Mode::STOPPED && !rig.drive.armReady(rig.now));
  assert(rig.drive.output().right.mode == Pins::COAST);
  assert(rig.sample.right.ticks == 293 && rig.sample.left.ticks == 159);
}

void loaded_breakaway_and_run() {
  Rig rig(&loaded);
  rig.powered_output = true;
  rig.enter();
  rig.arm();
  rig.targets(81, 80);
  rig.tick();
  assert(rig.drive.output().right.pwm == 180 && rig.drive.output().left.pwm == 180);
  bool right_running_before_left = false;
  bool right_moving = false, left_moving = false;
  for (int i = 0; i < 20; ++i) {
    const auto output = rig.drive.output();
    assert(output.right.pwm <= 235 && output.left.pwm <= 235);
    // The historical loads cannot break away at the discarded 160 cap.
    right_moving |= output.right.pwm >= 215;
    left_moving |= output.left.pwm >= 225;
    if (rig.sample.right.ticks >= 15 && rig.sample.left.ticks < 15) {
      right_running_before_left = true;
      assert(output.right.pwm == 170 && output.left.pwm >= 225);
    }
    rig.targets(81, 80);  // Repeated CVEL packets cannot restart the ramp.
    rig.tick(20, right_moving && output.right.mode == Pins::DRIVE ? 2 : 0,
             left_moving && output.left.mode == Pins::DRIVE ? 2 : 0);
    assert(rig.drive.mode() == Mode::ARMED);
  }
  assert(right_running_before_left && rig.sample.left.ticks >= 15);
  assert(rig.drive.output().right.pwm >= 170 && rig.drive.output().right.pwm < 235);
  assert(rig.drive.output().left.pwm >= 135 && rig.drive.output().left.pwm < 235);

  // When the right wheel lags its commanded path, the correction must
  // not equalize the intentional steering target difference.
  for (int i = 0; i < 6; ++i) {
    rig.targets(110, 60);
    rig.tick(20, 1, 1);
  }
  assert(rig.drive.output().right.pwm > 170);
  assert(rig.drive.output().left.pwm == 135 || rig.drive.output().left.mode == Pins::COAST);
  rig.targets(110, 0);
  assert(rig.drive.output().left.mode == Pins::BRAKE);
  rig.drive.priorityStop(rig.now);
  rig.checkBrake("STOP_REQUESTED");
}

void manual_motion_blocked() {
  Rig rig(&loaded);
  rig.powered_output = true;
  rig.enter();
  auto arm = [&] { assert(rig.drive.arm(rig.now, rig.drive.epoch(), rig.now + 250, true)); };
  arm();
  const auto failed_epoch = rig.drive.epoch();
  for (int i = 0; i < 24; ++i) {
    rig.targets(81, 80);
    rig.tick();
  }
  rig.checkBrake("BREAKAWAY_NOT_FOUND");
  assert(rig.drive.mode() == Mode::BRAKING);
  assert(rig.drive.blockedEpoch() == failed_epoch + 1);
  assert(rig.drive.faultSnapshot().right.last_drive_pwm == 235);
  assert(!rig.drive.arm(rig.now, rig.drive.epoch(), rig.now + 250, true));
  rig.drive.priorityStop(rig.now);
  assert(std::strcmp(rig.drive.blockedReason(), "BREAKAWAY_NOT_FOUND") == 0);
  rig.settle();
  assert(!rig.drive.arm(rig.now, rig.drive.epoch(), rig.now + 250));
  arm();
  assert(rig.drive.blockedReason() == nullptr);
  assert(!rig.drive.target(rig.now, failed_epoch, 1, rig.now + 250, 81, 80));
  for (int i = 0; i <= 15; ++i) {
    rig.targets(-81, -80);
    rig.tick(20, i ? -2 : 0, i ? -2 : 0);
    assert(rig.drive.mode() == Mode::ARMED);
    assert(rig.drive.output().right.pwm < 0);
  }
  for (int i = 0; i < 15; ++i) {
    rig.targets(-81, -80);
    rig.tick();
  }
  rig.checkBrake("WHEEL_PROGRESS_MISSING");
  assert(rig.drive.mode() == Mode::BRAKING);
  rig.sample.right.overflow = true;
  rig.tick();
  rig.checkBrake("ENCODER_SAMPLE_INVALID");
  assert(rig.drive.mode() == Mode::FAULT);
  rig.drive.priorityStop(rig.now);
  assert(!rig.drive.arm(rig.now, rig.drive.epoch(), rig.now + 250, true));

  Rig unverified(&loaded);
  unverified.powered_output = true;
  unverified.enter();
  assert(unverified.drive.arm(unverified.now, unverified.drive.epoch(), unverified.now + 250, true));
  for (int i = 0; i < 24; ++i) {
    unverified.targets(81, 80);
    unverified.tick();
  }
  for (int i = 0; i < 60 && unverified.drive.mode() != Mode::FAULT; ++i)
    unverified.tick(20, 1, 0);
  unverified.checkBrake("STOP_SETTLE_TIMEOUT");
  assert(unverified.drive.mode() == Mode::FAULT);
}

void loaded_stall_and_turn() {
  {
    Rig rig(&loaded);
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    const auto armed_epoch = rig.drive.epoch();
    for (int i = 0; i < 23; ++i) {
      rig.targets(81, 80);
      rig.tick();
      assert(rig.drive.mode() == Mode::ARMED);
    }
    assert(rig.drive.output().right.pwm == 235);
    rig.tick();
    rig.checkBrake("BREAKAWAY_NOT_FOUND");
    assert(rig.drive.mode() == Mode::FAULT);
    assert(!rig.drive.target(rig.now, armed_epoch, 24, rig.now + 250, 81, 80));
    assert(std::strcmp(rig.drive.targetRefusal(), "CONTINUOUS_NOT_ARMED") == 0);
  }
  {
    Rig rig(&loaded);
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    rig.targets(51, -50);
    rig.tick();
    assert(rig.drive.output().right.pwm == 205 && rig.drive.output().left.pwm == -205);
    for (int i = 0; i < 15; ++i) {
      rig.targets(51, -50);
      rig.tick(20, 1, -1);
    }
    assert(rig.drive.output().right.pwm == 180 && rig.drive.output().left.pwm == -180);
    for (int i = 0; i < 15; ++i) {
      rig.targets(51, -50);
      rig.tick();
    }
    rig.checkBrake("WHEEL_PROGRESS_MISSING");
  }
  {
    Rig rig(&loaded);
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    rig.targets(81, 80);
    rig.tick();
    rig.tick(20, 8, 8);
    rig.tick(20, 8, 8);
    rig.tick(20, 8, 8);
    rig.tick(20, 8, 8);
    assert(rig.drive.output().right.mode == Pins::COAST && rig.drive.output().left.mode == Pins::COAST);
    while (rig.drive.mode() == Mode::ARMED) rig.tick();
    rig.checkBrake("COMMAND_WATCHDOG");
  }
}

int64_t sampleClock() {
  static int64_t t = 0;
  return ++t;
}

void telemetry_sequence() {
  WheelEncoderTelemetry encoder;
  WheelEncoderSample uart{};
  assert(encoder.snapshot(sampleClock, uart) && uart.sequence == 1);
  for (int i = 0; i < 20; ++i) {
    encoder.recordRightEdge(false);
    encoder.recordLeftEdge(false);
    WheelEncoderTotals control{};
    assert(encoder.readTotals(sampleClock, control));
    assert(control.right.ticks == i + 1 && control.left.ticks == -(i + 1));
  }
  assert(encoder.snapshot(sampleClock, uart) && uart.sequence == 2);
  assert(uart.right.ticks == 20 && uart.left.ticks == -20);
}


void recorded_opposite_direction() {
  for (const auto output : {Pins::COAST, Pins::DRIVE, Pins::BRAKE}) {
    Rig rig(&loaded);
    rig.enter();
    rig.arm();
    rig.targets(68, -68);
    rig.drive.noteAppliedOutputs({{output, output == Pins::DRIVE ? 175 : 0}, {Pins::DRIVE, -220}}, true);
    if (output == Pins::BRAKE) {
      // A target can replace a drive output between encoder samples.
      rig.drive.noteAppliedOutputs({{Pins::DRIVE, 175}, {Pins::DRIVE, -220}});
      rig.drive.noteAppliedOutputs({{Pins::BRAKE, 0}, {Pins::DRIVE, -220}});
    }
    rig.tick(20, -2, -2);
    rig.checkBrake("WHEEL_WRONG_DIRECTION");
    assert(rig.drive.mode() == Mode::FAULT);
    const auto &right = rig.drive.rightDirectionEvidence();
    assert(right.applied.mode == output && right.ticks == -2);
    assert(right.mixed == (output == Pins::BRAKE));
    assert(rig.drive.leftDirectionEvidence().ticks == -2);
    rig.drive.priorityStop(rig.now);
    assert(!rig.drive.arm(rig.now, rig.drive.epoch(), rig.now + 250, true));
  }
}

void rate_guard() {
  // Repeated direct commands must not reset the protection window.
  auto step = [](Rig &rig, uint32_t us, int32_t r, int32_t l) {
    assert(rig.drive.target(
        rig.now, rig.drive.epoch(),
        rig.drive.sequence() + 1,
        rig.now + 250, 225, 225, true));

    rig.sample.monotonicUs +=
        static_cast<int64_t>(us) - 20000;

    rig.tick(20, r, l);
  };

  // Previous fault: 12 counts / 19.997 ms = 600.090...
  {
    Rig rig(&loaded);
    rig.enter();
    rig.arm();

    for (int i = 0; i < 10; ++i)
      step(rig, 19997, 12, 8);

    assert(rig.drive.mode() == Mode::ARMED);
    assert(rig.drive.output().right.pwm == 225);
    assert(rig.drive.output().left.pwm == 225);
  }

  // Previous fault: 12 counts / 19.936 ms = 601.926...
  {
    Rig rig(&loaded);
    rig.enter();
    rig.arm();

    for (int i = 0; i < 10; ++i)
      step(rig, 19936, 10, 12);

    assert(rig.drive.mode() == Mode::ARMED);
  }

  // Sustained overspeed must fault despite renewed commands.
  {
    Rig rig(&loaded);
    rig.enter();
    rig.arm();

    for (int i = 0; i < 5; ++i)
      step(rig, 20000, 13, 10);

    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("WHEEL_OVERSPEED_WINDOW");
    assert(std::strcmp(rig.drive.faultWheel(), "RIGHT") == 0);
  }

  // Clearly excessive instantaneous rate: 700 ticks/s.
  {
    Rig rig(&loaded);
    rig.enter();
    rig.arm();

    step(rig, 20000, 10, 14);

    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("WHEEL_OVERSPEED_INSTANT");
    assert(std::strcmp(rig.drive.faultWheel(), "LEFT") == 0);
  }

  // Wrong direction remains an immediate fault.
  {
    Rig rig(&loaded);
    rig.enter();
    rig.arm();

    step(rig, 20000, -2, 10);

    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("WHEEL_WRONG_DIRECTION");
  }

  // Direct mode retains the watchdog.
  {
    Rig rig(&loaded);
    rig.enter();
    rig.arm();

    step(rig, 20000, 10, 10);
    step(rig, 20000, 10, 10);

    while (rig.drive.mode() == Mode::ARMED)
      rig.tick(20, 10, 10);

    rig.checkBrake("COMMAND_WATCHDOG");
  }
}


void stop_settle_retry() {
  auto prepare = [](Rig &rig) {
    rig.powered_output = true;
    rig.enter();
    rig.arm();

    assert(rig.drive.target(
        rig.now, rig.drive.epoch(),
        rig.drive.sequence() + 1,
        rig.now + 250, -225, -225, true));

    rig.tick(20, -8, -8);
    rig.tick(20, -8, -8);
    rig.tick(20, -8, -8);

    rig.drive.priorityStop(rig.now);

    for (int i = 0; i < 20; ++i)
      rig.tick();

    assert(rig.drive.mode() == Mode::COAST_SETTLING);
  };

  // Reproduce the observed single positive edge
  // on the right wheel after reverse motion.
  {
    Rig rig(&loaded);
    prepare(rig);

    const auto epoch = rig.drive.epoch();

    rig.tick(20, 1, 0);

    assert(rig.drive.mode() == Mode::BRAKING);
    assert(rig.drive.epoch() == epoch);

    rig.checkBrake("STOP_REQUESTED");

    assert(!rig.drive.arm(
        rig.now, epoch, rig.now + 250));

    for (int i = 0; i < 19; ++i)
      rig.tick();

    assert(rig.drive.mode() == Mode::BRAKING);

    rig.tick();
    assert(rig.drive.mode() == Mode::COAST_SETTLING);

    for (int i = 0; i < 3; ++i)
      rig.tick();

    assert(rig.drive.mode() == Mode::STOPPED);
    assert(rig.drive.armReady(rig.now));
    assert(rig.drive.output().right.mode == Pins::COAST);
    assert(rig.drive.output().left.mode == Pins::COAST);
  }

  // The same behavior must be symmetric.
  {
    Rig rig(&loaded);
    prepare(rig);

    rig.tick(20, 0, -1);

    assert(rig.drive.mode() == Mode::BRAKING);

    for (int i = 0; i < 23; ++i)
      rig.tick();

    assert(rig.drive.mode() == Mode::STOPPED);
  }

  // Multiple edges remain a hard fault.
  {
    Rig rig(&loaded);
    prepare(rig);

    rig.tick(20, 2, 0);

    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("MOVEMENT_AFTER_BRAKE_RELEASE");
  }

  // Simultaneous movement of both wheels is not
  // classified as a single encoder edge.
  {
    Rig rig(&loaded);
    prepare(rig);

    rig.tick(20, 1, -1);

    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("MOVEMENT_AFTER_BRAKE_RELEASE");
  }

  // No second retry, including after a repeated STOP.
  {
    Rig rig(&loaded);
    prepare(rig);

    rig.tick(20, 1, 0);
    rig.drive.priorityStop(rig.now);

    for (int i = 0; i < 20; ++i)
      rig.tick();

    assert(rig.drive.mode() == Mode::COAST_SETTLING);

    rig.tick(20, 1, 0);

    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("MOVEMENT_AFTER_BRAKE_RELEASE");
  }

  // The retry must not extend the absolute STOP deadline.
  {
    Rig rig(&loaded);
    prepare(rig);

    rig.tick(20, 1, 0);

    const auto until = rig.now + 780;

    while (rig.now < until &&
           rig.drive.mode() != Mode::FAULT) {

      if (rig.now == until - 400)
        rig.drive.priorityStop(rig.now);

      rig.tick(20, 1, 0);
    }

    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("STOP_SETTLE_TIMEOUT");
  }
}


void adaptive_velocity() {
  auto profile = loaded;
  profile.start_pwm = 210;
  profile.adaptive_load = true;

  auto prepare = [&](Rig &rig) {
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    rig.targets(250, 250);
    rig.tick();

    assert(rig.drive.output().right.pwm == 210);
    assert(rig.drive.output().left.pwm == 210);

    for (int i = 0; i < 15; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 1, 1);
      assert(rig.drive.mode() == Mode::ARMED);
    }
  };

  // Both wheels remain moving, but below requested speed.
  // Compensation must increase before either wheel stalls.
  {
    Rig rig(&profile);
    prepare(rig);

    for (int i = 0; i < 20; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 1, 1);

      assert(rig.drive.mode() == Mode::ARMED);
      assert(rig.drive.output().right.pwm <= 235);
      assert(rig.drive.output().left.pwm <= 235);
    }

    assert(rig.drive.output().right.pwm >= 225);
    assert(rig.drive.output().left.pwm >= 225);

    // Reduce the requested speed: discard accumulated effort.
    rig.targets(100, 100);
    rig.tick(20, 1, 1);

    assert(rig.drive.output().right.pwm < 235);
    assert(rig.drive.output().left.pwm < 235);

    rig.drive.priorityStop(rig.now);
    rig.checkBrake("STOP_REQUESTED");
  }

  // Illustrative PWM-dependent response to increased load.
  // This is a synthetic plant, not a calibrated motor model.
  {
    Rig rig(&profile);
    prepare(rig);

    bool right_recovered = false;
    bool left_recovered = false;

    for (int i = 0; i < 40; ++i) {
      const auto out = rig.drive.output();

      const int r = out.right.mode == Pins::DRIVE
          ? (out.right.pwm >= 225 ? 5 : 1) : 0;
      const int l = out.left.mode == Pins::DRIVE
          ? (out.left.pwm >= 225 ? 5 : 1) : 0;

      right_recovered |= r == 5;
      left_recovered |= l == 5;

      rig.targets(250, 250);
      rig.tick(20, r, l);

      assert(rig.drive.mode() == Mode::ARMED);
      assert(rig.drive.output().right.pwm <= 235);
      assert(rig.drive.output().left.pwm <= 235);
    }

    assert(right_recovered && left_recovered);

    // Simulated overspeed must take priority over extra effort.
    for (int i = 0; i < 10; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 8, 8);
    }

    assert(rig.drive.output().right.mode == Pins::COAST);
    assert(rig.drive.output().left.mode == Pins::COAST);

    rig.drive.priorityStop(rig.now);
    rig.checkBrake("STOP_REQUESTED");
  }

  // A true jam must still latch FAULT within the existing budget.
  {
    Rig rig(&profile);
    prepare(rig);

    const auto jam_started = rig.now;

    for (int i = 0;
         i < 15 && rig.drive.mode() == Mode::ARMED;
         ++i) {
      rig.targets(250, 250);
      rig.tick(20, 0, 5);
    }

    assert(rig.drive.mode() == Mode::FAULT);
    assert(rig.now - jam_started <= 300);
    assert(std::strcmp(rig.drive.faultWheel(), "RIGHT") == 0);
    rig.checkBrake("WHEEL_PROGRESS_MISSING");
  }

  // No renewed commands: firmware watchdog remains independent.
  {
    Rig rig(&profile);
    prepare(rig);

    while (rig.drive.mode() == Mode::ARMED)
      rig.tick(20, 1, 1);

    rig.checkBrake("COMMAND_WATCHDOG");
  }
}


void smooth_velocity_control() {
  auto profile = loaded;
  profile.start_pwm = 210;
  profile.smooth_velocity = true;

  auto prepare = [&](Rig &rig) {
    rig.powered_output = true;
    rig.enter();
    rig.arm();
    rig.targets(250, 250);
    rig.tick();

    assert(rig.drive.output().right.pwm == 210);
    assert(rig.drive.output().left.pwm == 210);

    for (int i = 0; i < 19; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 5, 5);
      assert(rig.drive.mode() == Mode::ARMED);
    }

    assert(rig.drive.output().right.mode == Pins::DRIVE);
    assert(rig.drive.output().left.mode == Pins::DRIVE);
  };

  // Stable measured speed retains the learned effort.
  {
    Rig rig(&profile);
    prepare(rig);

    const int r = rig.drive.output().right.pwm;
    const int l = rig.drive.output().left.pwm;

    for (int i = 0; i < 20; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 5, 5);
      assert(rig.drive.output().right.mode == Pins::DRIVE);
      assert(rig.drive.output().left.mode == Pins::DRIVE);
      assert(rig.drive.output().right.pwm == r);
      assert(rig.drive.output().left.pwm == l);
    }

    // Existing relative overspeed guard still requests Coast.
    for (int i = 0; i < 10; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 6, 6);
    }

    assert(rig.drive.output().right.mode == Pins::COAST);
    assert(rig.drive.output().left.mode == Pins::COAST);

    // Return from Coast without repeating full breakaway effort.
    for (int i = 0; i < 10; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 5, 5);
    }

    assert(rig.drive.output().right.mode == Pins::DRIVE);
    assert(rig.drive.output().left.mode == Pins::DRIVE);
    assert(rig.drive.output().right.pwm < r);
    assert(rig.drive.output().left.pwm < l);

    const int before = rig.drive.output().right.pwm;

    rig.targets(100, 100);
    rig.tick(20, 2, 2);

    assert(rig.drive.output().right.pwm < before);

    rig.drive.priorityStop(rig.now);
    rig.checkBrake("STOP_REQUESTED");
  }

  // Asymmetric load: increase effort for the slower wheel,
  // while retaining a distinct target for each wheel.
  {
    Rig rig(&profile);
    prepare(rig);

    const int before = rig.drive.output().right.pwm;

    for (int i = 0; i < 30; ++i) {
      rig.targets(250, 250);
      rig.tick(20, 1, 5);

      assert(rig.drive.mode() == Mode::ARMED);
      assert(rig.drive.output().right.pwm <= 235);
      assert(rig.drive.output().left.pwm <= 235);
    }

    assert(rig.drive.output().right.pwm > before);
    assert(rig.drive.output().right.pwm >= 225);

    // True jam remains a fault under the old time budget.
    const auto jam_at = rig.now;

    for (int i = 0;
         i < 15 && rig.drive.mode() == Mode::ARMED;
         ++i) {
      rig.targets(250, 250);
      rig.tick(20, 0, 5);
    }

    assert(rig.drive.mode() == Mode::FAULT);
    assert(rig.now - jam_at <= 300);
    assert(std::strcmp(rig.drive.faultWheel(), "RIGHT") == 0);
    rig.checkBrake("WHEEL_PROGRESS_MISSING");
  }

  // Independent command watchdog.
  {
    Rig rig(&profile);
    prepare(rig);

    while (rig.drive.mode() == Mode::ARMED)
      rig.tick(20, 5, 5);

    rig.checkBrake("COMMAND_WATCHDOG");
  }

  // Zero target remains an immediate Brake.
  {
    Rig rig(&profile);
    prepare(rig);

    rig.targets(0, 0);

    assert(rig.drive.output().right.mode == Pins::BRAKE);
    assert(rig.drive.output().left.mode == Pins::BRAKE);
  }
}

// All accepted CVEL wheel targets from ClPASt, in sequence order.
// Encoder inputs below are controlled stimuli, with a near-stall on the left.
void low_speed_approach() {
  auto profile = loaded;
  profile.right.rolling_min_pwm = profile.left.rolling_min_pwm = 170;
  profile.start_pwm = 210;
  profile.smooth_velocity = true;
  Rig rig(&profile);
  rig.powered_output = true;
  rig.enter();
  rig.arm();

  const int targets[][2] = {
      {233, 271}, {233, 271}, {232, 271}, {232, 271}, {233, 271}, {235, 269},
      {235, 269}, {235, 269}, {232, 272}, {237, 267}, {237, 267}, {245, 259},
      {251, 253}, {251, 253}, {255, 249}, {260, 244}, {237, 208}, {237, 208},
      {229, 179}, {214, 163}, {214, 163}, {199, 152}, {185, 137}, {174, 128},
      {174, 128}, {167, 120}, {160, 114}, {160, 114}, {155, 108}, {151, 104},
      {149, 102}, {149, 102}, {146, 101}, {144, 98}, {144, 98}, {140, 94},
      {129, 88}, {119, 81}, {119, 81}, {106, 74}, {96, 66}, {96, 66},
      {89, 61}, {84, 57}, {84, 57}, {84, 57}, {84, 57}, {90, 51},
      {90, 51}, {94, 47},
  };
  bool left_recovered = false;
  bool left_recovery_seen = false;
  for (int i = 0; i < 50; ++i) {
    rig.targets(targets[i][0], targets[i][1]);
    // Use 80 ms command slots. After the slow approach begins, two zero
    // windows challenge recovery, followed by resumed signed progress.
    for (int tick = 0; tick < 4; ++tick) {
      const int right = (targets[i][0] + 25) / 50;
      const int left = i >= 42 && i <= 43 ? 0 : (targets[i][1] + 25) / 50;
      rig.tick(20, right, left);
      const auto output = rig.drive.output();
      const auto trace = rig.drive.tractionTraceState();
      assert(rig.drive.mode() == Mode::ARMED);
      if (i == 0 && tick == 0) {
        assert(output.right.pwm == 210 && output.left.pwm == 210);
      }
      if (output.left.mode == Pins::DRIVE) {
        assert(output.left.pwm >= profile.left.rolling_min_pwm);
      }
      if (output.right.mode == Pins::DRIVE) {
        assert(output.right.pwm >= profile.right.rolling_min_pwm);
      }
      if (trace.left.recovering && !left_recovery_seen) {
        assert(output.left.pwm >= profile.start_pwm);
        left_recovery_seen = true;
      }
      if (i > 43 && left_recovery_seen && !trace.left.recovering) left_recovered = true;
    }
  }
  assert(left_recovery_seen && left_recovered);
  rig.drive.priorityStop(rig.now);
  rig.checkBrake("STOP_REQUESTED");
}

// 9epocH accepted targets, with controlled feedback reproducing the last
// right-wheel stall and the isolated late left-wheel tick.
void low_speed_stall() {
  auto profile = loaded;
  profile.right.rolling_min_pwm = profile.left.rolling_min_pwm = 170;
  profile.start_pwm = 210;
  profile.smooth_velocity = true;
  Rig rig(&profile);
  rig.powered_output = true;
  rig.enter();
  rig.arm();
  const int targets[][2] = {
      {265, 239}, {265, 239}, {264, 240}, {264, 240}, {262, 242}, {260, 244},
      {260, 244}, {257, 247}, {253, 251}, {254, 250}, {254, 250}, {254, 249},
      {254, 250}, {254, 250}, {253, 251}, {252, 252}, {232, 231}, {232, 231},
      {202, 223}, {180, 206}, {180, 206}, {163, 190}, {146, 173}, {133, 162},
      {133, 162}, {122, 153}, {115, 146}, {115, 146}, {108, 142}, {103, 138},
      {101, 136}, {101, 136}, {100, 135}, {100, 135}, {100, 135},
  };
  uint64_t right_stall_since = 0;
  bool recovery_seen = false;
  for (int i = 0; i < 35 && rig.drive.mode() == Mode::ARMED; ++i) {
    rig.targets(targets[i][0], targets[i][1]);
    for (int tick = 0; tick < 4 && rig.drive.mode() == Mode::ARMED; ++tick) {
      const int right = i < 31 ? (targets[i][0] + 25) / 50 : 0;
      const int left = i < 31 ? (targets[i][1] + 25) / 50 : (i == 34 && tick == 1);
      if (right) right_stall_since = rig.now + 20;
      rig.tick(20, right, left);
      const auto output = rig.drive.output();
      for (const auto wheel : {output.right, output.left}) {
        if (wheel.mode == Pins::DRIVE) {
          assert(wheel.pwm >= 170 && wheel.pwm <= 235);
        } else {
          assert(wheel.pwm == 0);
        }
      }
      if (!recovery_seen && rig.drive.tractionTraceState().right.recovering) {
        assert(output.right.pwm >= 210);
        recovery_seen = true;
      }
    }
  }
  assert(recovery_seen);
  assert(rig.drive.mode() == Mode::FAULT);
  assert(std::strcmp(rig.drive.faultWheel(), "RIGHT") == 0);
  assert(rig.now - right_stall_since == profile.stall_timeout_ms);
  rig.checkBrake("WHEEL_PROGRESS_MISSING");
}

// Fixed-feedback sBSzs1 replay. It checks control decisions and does not
// simulate how a changed PWM would affect vehicle dynamics.
void speed_hysteresis_replay() {
  auto profile = loaded;
  profile.right.rolling_min_pwm = profile.left.rolling_min_pwm = 170;
  profile.start_pwm = 210;
  profile.smooth_velocity = true;
  Rig rig(&profile);
  rig.powered_output = true;
  rig.enter();
  rig.arm();
  struct TransitionCount {
    unsigned resumes = 0;
    bool seen_drive = false;
    bool driving = false;

    void observe(Drive::WheelOutput output) {
      const bool next = output.mode == Pins::DRIVE;
      assert(next ? output.pwm >= 170 && output.pwm <= 235 : output.pwm == 0);
      if (next && seen_drive && !driving) ++resumes;
      seen_drive |= next;
      driving = next;
    }
  } right, left;
  int rt, lt, dr, dl;
  unsigned frames = 0;
  while (std::cin >> rt >> lt >> dr >> dl) {
    rig.targets(rt, lt);
    rig.tick(20, dr, dl);
    assert(rig.drive.mode() == Mode::ARMED);
    right.observe(rig.drive.output().right);
    left.observe(rig.drive.output().left);
    ++frames;
  }
  assert(frames == 148);
  assert(right.resumes == 2 && left.resumes == 4);
  rig.drive.priorityStop(rig.now);
  rig.checkBrake("STOP_REQUESTED");
}

void traction_trace() {
  auto profile = loaded;
  profile.start_pwm = 210;
  profile.smooth_velocity = true;
  Rig traced(&profile), reference(&profile);
  ContinuousTractionTrace<4> journal;
  using Record = ContinuousTractionTrace<4>::Record;
  Record row{};
  for (auto *rig : {&traced, &reference}) {
    rig->powered_output = true;
    rig->enter();
    rig->arm();
  }
  auto step = [&](int right, int left, int32_t target = 250) {
    for (auto *rig : {&traced, &reference}) {
      rig->targets(target, target);
      rig->tick(20, right, left);
    }
    const auto &out = traced.drive.output();
    journal.capture(traced.now * 1000, traced.drive, out);
    assert(out.right.mode == reference.drive.output().right.mode);
    assert(out.left.mode == reference.drive.output().left.mode);
    assert(out.right.pwm == reference.drive.output().right.pwm);
    assert(out.left.pwm == reference.drive.output().left.pwm);
    assert(traced.drive.mode() == reference.drive.mode());
    assert(traced.drive.deadline() == reference.drive.deadline());
    assert(journal.read(journal.next() - 1, row));
  };

  step(0, 0);
  assert(row.right.state.traction == 1 && row.left.state.traction == 1);
  assert(!row.sync_active && row.right.applied_pwm == 210 && row.left.applied_pwm == 210);
  assert(row.encoder_us == traced.sample.monotonicUs && row.applied_us == traced.now * 1000);
  for (int i = 0; i < 3; ++i) step(5, 2);
  assert(row.right.state.traction == 2 && row.left.state.traction == 1);
  assert(row.right.state.launch_ticks == 15 && row.left.state.launch_ticks == 6);
  assert(!row.sync_active);
  for (int i = 0; i < 5; ++i) step(5, 2);
  assert(row.left.state.traction == 2 && !row.sync_active);
  step(5, 5);
  assert(row.sync_active && row.right.state.filtered_valid && row.right.state.filtered_mps > 0);
  ContinuousTractionTrace<4> sampled;
  const auto observe = [&](uint64_t elapsed_us) {
    sampled.captureTick(traced.now * 1000 + elapsed_us, traced.drive, traced.drive.output());
  };
  observe(0);
  observe(20000);
  assert(sampled.next() == 2);
  observe(100000);
  assert(sampled.next() == 3);
  for (int i = 0; i < 5; ++i) step(10, 10, 100);
  assert(row.right.state.traction == 3 && row.right.applied_mode == Pins::COAST);
  assert(row.right.applied_pwm == 0 && row.right.target_ticks_s == 100);
  for (int i = 0; i < 5 && row.right.state.traction == 3; ++i) step(0, 0, 100);
  assert(row.right.state.traction == 1 && row.right.applied_pwm == 210);

  for (auto *rig : {&traced, &reference}) {
    rig->drive.priorityStop(rig->now);
    rig->checkBrake("STOP_REQUESTED");
  }
  journal.capture(traced.now * 1000, traced.drive, traced.drive.output());
  assert(journal.oldest() == journal.next() - 4);
  assert(!journal.read(1, row) && !journal.read(journal.next(), row));
  assert(journal.read(journal.next() - 1, row));
  assert(row.mode == Mode::BRAKING && !row.sync_active);
  assert(row.right.applied_mode == Pins::BRAKE && row.left.applied_mode == Pins::BRAKE);
}

void load_recovery() {
  auto profile = loaded;
  profile.right.rolling_min_pwm = profile.left.rolling_min_pwm = 170;
  profile.start_pwm = 210;
  profile.smooth_velocity = true;

  const int signs[][2] = {{1, 1}, {-1, 1}, {1, -1}};
  for (const auto &sign : signs) {
    for (int feedback = 0; feedback < 3; ++feedback) {
      Rig rig(&profile);
      rig.powered_output = true;
      rig.enter();
      rig.arm();
      const auto step = [&](int left) {
        rig.targets(sign[0] * 59, sign[1] * 58);
        rig.tick(20, sign[0], sign[1] * left);
      };
      for (int tick = 0; tick < 40; ++tick) step(1);
      for (int tick = 0; tick < 10 && !rig.drive.tractionTraceState().left.recovering; ++tick) {
        step(0);
      }
      assert(rig.drive.mode() == Mode::ARMED && rig.drive.tractionTraceState().left.recovering);
      const auto recovery = rig.now;
      int held_effort = -1;
      bool coast = false;
      uint64_t first_peak = 0;
      for (int tick = 1; tick <= 26 && rig.drive.mode() == Mode::ARMED; ++tick) {
        // Sparse progress, normal progress, or an overspeed burst
        // small enough to leave the 15-count recovery unfinished.
        const int left = feedback == 0 ? tick % 9 == 0
            : feedback == 1 ? 1 : tick <= 3 ? 4 : 0;
        step(left);
        const auto output = rig.drive.output().left;
        if (output.mode == Pins::COAST) {
          coast = true;
          assert(output.pwm == 0);
        }
        const int effort = output.pwm * sign[1];
        assert(effort >= 0 && effort <= profile.maximum_pwm);
        if (feedback == 1 && tick >= 6 && rig.drive.tractionTraceState().left.recovering) {
          if (held_effort < 0) held_effort = effort;
          assert(effort <= held_effort);
        }
        if (effort == profile.maximum_pwm && !first_peak) first_peak = rig.now;
      }
      if (feedback == 0) {
        assert(first_peak && first_peak - recovery <= 120);
        assert(rig.drive.mode() == Mode::FAULT);
        rig.checkBrake("WHEEL_PROGRESS_MISSING");
        assert(std::strcmp(rig.drive.faultWheel(), "LEFT") == 0);
        assert(rig.now - recovery == 460);
        assert(rig.drive.faultSnapshot().left.no_progress_ms < profile.stall_timeout_ms);
      } else if (feedback == 1) {
        assert(rig.drive.mode() == Mode::ARMED);
        assert(!rig.drive.tractionTraceState().left.recovering);
        assert(held_effort >= 0);
      } else {
        assert(coast && rig.drive.mode() == Mode::FAULT);
        assert(rig.now - recovery <= 460);
        rig.checkBrake("WHEEL_PROGRESS_MISSING");
      }
    }
  }
}

void recorded_recovery_effort() {
  constexpr int start_pwm = 205;
  int early_progress_pwm = start_pwm, late_progress_pwm = start_pwm;
  int first_max_early = -1, first_max_late = -1;
  int ms, old_pwm, minimum_ticks, maximum_ticks;
  float target, measured, quantum;
  while (std::cin >> ms >> target >> measured >> quantum >> minimum_ticks >> maximum_ticks >> old_pwm) {
    assert(0 <= minimum_ticks && minimum_ticks <= maximum_ticks && maximum_ticks < 15);
    assert(old_pwm >= start_pwm && old_pwm <= loaded.maximum_pwm);
    assert(0 <= ms && ms < 450);
    if (ms > 0) {
      if (velocitySmoothRecoveryNeedsEffort(target, measured, quantum,
          (15 - maximum_ticks) * loaded.left.meters_per_tick, 450 - ms)) {
        early_progress_pwm = std::min(early_progress_pwm + loaded.ramp_step_pwm, loaded.maximum_pwm);
      }
      if (velocitySmoothRecoveryNeedsEffort(target, measured, quantum,
          (15 - minimum_ticks) * loaded.left.meters_per_tick, 450 - ms)) {
        late_progress_pwm = std::min(late_progress_pwm + loaded.ramp_step_pwm, loaded.maximum_pwm);
      }
    }
    if (early_progress_pwm == loaded.maximum_pwm && first_max_early < 0) first_max_early = ms;
    if (late_progress_pwm == loaded.maximum_pwm && first_max_late < 0) first_max_late = ms;
    std::cout << ms << ' ' << old_pwm << ' ' << early_progress_pwm << ' ' << late_progress_pwm << '\n';
  }
  assert(first_max_early == 120 && first_max_late == 120);
}

void coast_recovery_replay() {
  float target, speed, quantum, missing_m;
  int saved, remaining;
  assert(std::cin >> target >> speed >> quantum >> missing_m >> saved >> remaining);
  assert(velocitySmoothRecoveryNeedsEffort(target, speed, quantum, missing_m, remaining));
  const int remembered = velocitySmoothRememberedEffort(170, saved, target, speed, quantum);
  assert(remembered > 170 && remembered < saved);
  assert(velocitySmoothRememberedEffort(170, saved, target, target, quantum) == 170);
  assert(!velocitySmoothRecoveryNeedsEffort(target, target + .025f, quantum, missing_m, remaining));
  assert(!velocitySmoothRecoveryNeedsEffort(target, .04f, quantum, .001f, 100));
  std::cout << remembered << '\n';
}

int main(int argc, char **argv) {
  assert(argc == 2);
  const char *test = argv[1];
  if (std::strcmp(test, "signs") == 0) signed_feedback();
  else if (std::strcmp(test, "stop") == 0) priority_and_replay();
  else if (std::strcmp(test, "watchdog") == 0) watchdog_and_wrap();
  else if (std::strcmp(test, "faults") == 0) faults();
  else if (std::strcmp(test, "relocation") == 0) disarmed_relocation();
  else if (std::strcmp(test, "loaded") == 0) loaded_breakaway_and_run();
  else if (std::strcmp(test, "loaded_protection") == 0) loaded_stall_and_turn();
  else if (std::strcmp(test, "telemetry") == 0) telemetry_sequence();
  else if (std::strcmp(test, "recorded_opposite_direction") == 0) recorded_opposite_direction();
  else if (std::strcmp(test, "rate_guard") == 0) rate_guard();
  else if (std::strcmp(test, "stop_settle_retry") == 0) stop_settle_retry();
  else if (std::strcmp(test, "adaptive_velocity") == 0) adaptive_velocity();
  else if (std::strcmp(test, "smooth_velocity") == 0) smooth_velocity_control();
  else if (std::strcmp(test, "low_speed_approach") == 0) low_speed_approach();
  else if (std::strcmp(test, "low_speed_stall") == 0) low_speed_stall();
  else if (std::strcmp(test, "speed_hysteresis_replay") == 0) speed_hysteresis_replay();
  else if (std::strcmp(test, "traction_trace") == 0) traction_trace();
  else if (std::strcmp(test, "manual_motion_blocked") == 0) manual_motion_blocked();
  else if (std::strcmp(test, "load_recovery") == 0) load_recovery();
  else if (std::strcmp(test, "coast_recovery_replay") == 0) coast_recovery_replay();
  else if (std::strcmp(test, "recorded_recovery_effort") == 0) recorded_recovery_effort();
  else return 2;
}
