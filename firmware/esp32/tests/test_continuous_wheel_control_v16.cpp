#include <cassert>
#include <cstring>

#include "continuous_wheel_control.h"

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
    rig.checkBrake("WHEEL_RATE_UNSAFE");
    rig.drive.priorityStop(rig.now);
    assert(rig.drive.mode() == Mode::FAULT);
    rig.checkBrake("WHEEL_RATE_UNSAFE");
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
    rig.tick(20, 1, 0);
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
  else return 2;
}
