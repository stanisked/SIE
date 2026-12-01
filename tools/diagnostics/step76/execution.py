"""Pure Step 76 wheel-target recorder with a deliberately in-memory transport."""
from dataclasses import dataclass
from math import isfinite, tau

MAX_AGE_NS = 350_000_000  # Diagnostic lease only. It is not a physical stop budget.
ZERO = (0., 0.)


@dataclass(frozen=True)
class Velocity:
    linear_x: float
    angular_z: float
    stamp_ros_ns: int
    receipt_ros_ns: int
    receipt_monotonic_ns: int

    def deadline(self):
        if (not all(type(v) in (float, int) and isfinite(v) for v in (self.linear_x, self.angular_z))
                or not all(type(v) is int and v > 0 for v in
                           (self.stamp_ros_ns, self.receipt_ros_ns, self.receipt_monotonic_ns))):
            raise ValueError("INVALID_VELOCITY_OR_CLOCK")
        age = self.receipt_ros_ns - self.stamp_ros_ns
        if not 0 <= age < MAX_AGE_NS:
            raise ValueError("SOURCE_VELOCITY_STALE_OR_FUTURE")
        return self.receipt_monotonic_ns + MAX_AGE_NS - age


@dataclass(frozen=True)
class Wheels:
    right_m_s: float
    left_m_s: float
    right_rad_s: float
    left_rad_s: float
    right_ticks_s: float
    left_ticks_s: float


def wheel_targets(geometry, v, w):
    correction = geometry.track_width_m * w / 2
    right, left = v + correction, v - correction
    omega_r = 2 * right / geometry.effective_right_wheel_diameter_m
    omega_l = 2 * left / geometry.effective_left_wheel_diameter_m
    speeds = (right, left, omega_r, omega_l, omega_r / tau * geometry.right_encoder_ticks_per_rev,
              omega_l / tau * geometry.left_encoder_ticks_per_rev)
    if not all(isfinite(speed) for speed in speeds):
        raise ValueError("NONFINITE_WHEEL_TARGET")
    return Wheels(*speeds)


@dataclass(frozen=True)
class Decision:
    monotonic_ns: int
    intent: str
    reason: str
    wheel_targets: Wheels
    encoder_derived_wheel_rates: Wheels | None
    mock_delivered: bool
    physical_stop_verified: bool = False


class Recorder:
    """One pending target, with an irreversible STOP latch for each mock session."""

    def __init__(self, geometry):
        self.geometry = geometry
        self.pending = None
        self.feedback = None
        self.stop_latch = None
        self.command_stamp = 0
        self.feedback_stamp = 0
        self.latest_tick = 0
        self.link_up = True
        self.records = []

    def stop(self, reason="STOP_REQUESTED"):
        if self.stop_latch is None or reason == "STOP_REQUESTED":
            self.stop_latch = reason
        self.pending = None

    def offer(self, command):
        if self.stop_latch is not None:
            return False
        try:
            deadline = command.deadline()
            if command.stamp_ros_ns <= self.command_stamp or command.receipt_monotonic_ns < self.latest_tick:
                raise ValueError("COMMAND_OUT_OF_ORDER")
            targets = wheel_targets(self.geometry, command.linear_x, command.angular_z)
        except ValueError as exc:
            self.stop(str(exc))
            return False
        self.command_stamp = command.stamp_ros_ns
        self.pending = (command.receipt_monotonic_ns, deadline, targets)
        return True

    def observe_encoder_odometry(self, sample):
        try:
            deadline = sample.deadline()
            if sample.stamp_ros_ns <= self.feedback_stamp or sample.receipt_monotonic_ns < self.latest_tick:
                raise ValueError("ENCODER_ODOMETRY_OUT_OF_ORDER")
            rates = wheel_targets(self.geometry, sample.linear_x, sample.angular_z)
        except ValueError:
            self.feedback = None
            self.stop("ENCODER_ODOMETRY_INVALID")
            return False
        self.feedback_stamp = sample.stamp_ros_ns
        self.feedback = (sample.receipt_monotonic_ns, deadline, rates)
        return True

    def tick(self, now):
        if type(now) is not int or now <= 0 or now < self.latest_tick:
            raise ValueError("MONOTONIC_CLOCK_INVALID")
        self.latest_tick = now
        feedback = self.feedback[2] if self.feedback and self.feedback[0] <= now < self.feedback[1] else None
        if not self.link_up:
            self.stop("MOCK_LINK_LOST")
        if self.pending is not None:
            receipt, deadline, _ = self.pending
            if now < receipt:
                self.stop("COMMAND_RECEIPT_IN_FUTURE")
            elif now >= deadline:
                self.stop("COMMAND_EXPIRED")
        zero = wheel_targets(self.geometry, *ZERO)
        target = self.pending[2] if self.pending is not None else zero
        moving = (target.right_m_s, target.left_m_s) != ZERO
        if moving and feedback is None:
            self.stop("ENCODER_ODOMETRY_EXPIRED_OR_MISSING")
        if self.stop_latch is not None:
            decision = Decision(now, "STOP", self.stop_latch, zero,
                                feedback, self.link_up)
        elif moving:
            decision = Decision(now, "WHEEL_TARGET", "FRESH_COMMAND", target, feedback, True)
        else:
            decision = Decision(now, "ZERO", "ZERO_OR_NO_REQUEST", target, feedback, True)
        self.records.append(decision)
        return decision
