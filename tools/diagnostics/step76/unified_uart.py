"""One v16.1 UART owner for wheel targets and continuous odometry."""
from dataclasses import dataclass
from threading import Lock, get_ident
from time import monotonic_ns

from sie_ros2.wheel_odometry import WheelOdometry
from sie_ros2.wheel_odometry_uart import V16_RELOCATION_BUILD, V16_SUPERVISED_BUILD

from .execution import MAX_AGE_NS, Velocity, wheel_targets
from .motor_off_v16 import (
    LEASE_MS, decimal, require, validate_v16_state, validate_v16_status,
)

MS = 1_000_000
CLOCK_MARGIN_NS = 2 * MS
MIN_WIRE_BUDGET_MS = 20
TARGET_LIMIT = 300
# Rounded up from zfwtpi maxima (42.127 ms encoder, 69.834 ms status,
# 12.972 ms CVEL). These are scheduling budgets, not wire timeouts.
ENCODER_BUDGET_MS = 45
STATUS_BUDGET_MS = 80
TARGET_BUDGET_MS = MIN_WIRE_BUDGET_MS
AUDIT_INTERVAL_NS = 450 * MS
AUDIT_MAX_AGE_NS = 1_000 * MS
REVERSAL_REASON = "WHEEL_REVERSAL_REQUIRES_STOP_AND_REARM"


def firmware_targets(rates, *, scale_to_limit):
    pair = rates.right_ticks_s, rates.left_ticks_s
    peak = max(map(abs, pair))
    require(scale_to_limit or peak <= TARGET_LIMIT, "WHEEL_TARGET_LIMIT")
    scale = TARGET_LIMIT / peak if peak > TARGET_LIMIT else 1.0
    return tuple(round(value * scale) for value in pair), scale


@dataclass(frozen=True)
class ClockBracket:
    # Device sample was taken during this transaction, at host time in [sent, received].
    device_ns: int
    sent_ns: int
    received_ns: int
    resolution_ns: int = 0

    def bounds(self, host_ns):
        low = self.device_ns + host_ns - self.received_ns - CLOCK_MARGIN_NS
        high = self.device_ns + host_ns - self.sent_ns + CLOCK_MARGIN_NS + self.resolution_ns
        return low // MS, -(-high // MS)

    def deadline(self, now, valid_until):
        require(self.sent_ns <= self.received_ns <= now
                and now - self.received_ns < MAX_AGE_NS, "DEVICE_CLOCK_ANCHOR_STALE")
        low, high = self.bounds(now)
        expires, _ = self.bounds(valid_until)
        deadline = min(low + LEASE_MS, expires)
        require(deadline - high >= MIN_WIRE_BUDGET_MS, "NO_CAUSAL_DEVICE_DEADLINE")
        return deadline, low, high


@dataclass(frozen=True)
class DirectPwm:
    right_pwm: int
    left_pwm: int
    stamp_ros_ns: int
    receipt_ros_ns: int
    receipt_monotonic_ns: int

    def deadline(self):
        return Velocity(
            0.0, 0.0,
            self.stamp_ros_ns,
            self.receipt_ros_ns,
            self.receipt_monotonic_ns
        ).deadline()


class UnifiedUart:
    """Only the owner thread exchanges UART frames. Producers can offer velocity or STOP."""

    def __init__(self, session, geometry, *, acquisition_hz, max_interval_us, timing_check,
                 emit, publish, now=monotonic_ns, supervised_drive=False, trace=None):
        self.session = session
        self.engine = WheelOdometry(geometry, max_interval_us=max_interval_us)
        self.period_ns = round(1_000_000_000 / acquisition_hz)
        self.timing_check = timing_check
        self.emit = emit
        self.trace = trace
        self.publish = publish
        self.now = now
        self.supervised_drive = supervised_drive
        self.build = V16_SUPERVISED_BUILD if supervised_drive else V16_RELOCATION_BUILD
        self.owner = get_ident()
        self.lock = Lock()
        self.boot = None
        self.mode = None
        self.epoch = None
        self.claim_attempted = False
        self.armed = False
        self.armed_at = 0
        self.recovery_armed = False
        self.sequence = 0
        self.device_deadline = 0
        self.last_targets = (0, 0)
        self.last_direct = False
        self.last_status = None
        self.last_status_ns = 0
        self.directions = (0, 0)
        self.clock = None
        self.feedback_ns = None
        self.feedback_stationary = False
        self.last_audit_ns = None
        self.last_device_ms = None
        self.next_sample_ns = 0
        self.command_stamp = 0
        self.pending = None
        self.stop_pending = None
        self.stopping_reason = None
        self.stop_generation = 0
        self.fatal = False
        self.superseded = 0
        self.source_deadline = 0
        self.stop_reason = None
        self.phase = "preflight"
        self.totals = None
        self.transition = False
        self.transition_deadline = 0
        self.transition_ready_ns = None
        self.transition_poll_ns = 0
        self.manual_recovery = False
        self.motion_blocked = None
        self.blocked_settle_recorded = False

    def request(self, operation, *args):
        require(get_ident() == self.owner, "UART_OWNER_THREAD_REQUIRED")
        try:
            return self.session.request(self.phase, operation, *args)
        except (ValueError, OSError, RuntimeError, KeyboardInterrupt):
            self.mark_fatal()
            raise

    def set_stop_locked(self, reason):
        self.stop_generation += 1
        self.pending = None
        self.transition = False
        if self.stop_pending is None or reason == "OPERATOR_STOP":
            self.stop_pending = reason

    def drive_state(self):
        with self.lock:
            if self.stopping_reason is not None or self.stop_pending is not None:
                return "STOPPING", self.stopping_reason or self.stop_pending
            if self.armed or self.transition:
                return "ACTIVE", None
            return "STOPPED", self.stop_reason

    def request_stop(self, reason="OPERATOR_STOP", *, reuse_confirmed=False):
        with self.lock:
            if self.stopping_reason is not None:
                # A stop already on the wire suffices, but a planned reversal
                # must not be allowed to rearm after external cancellation.
                self.stop_generation += 1
                self.transition = False
                self.pending = None
                return self.stopping_reason
            if (reuse_confirmed and self.stop_pending is None and not self.armed
                    and not self.transition and self.stop_reason):
                return self.stop_reason
            self.set_stop_locked(reason)
            return self.stop_pending

    def begin_stop_locked(self, reason):
        self.stopping_reason = reason
        self.stop_pending = None
        self.armed = False
        self.pending = None

    def offer(self, command: Velocity, *, enforce_arm_stamp=False, continuation_sign=None):
        """Accept only the latest source command during authorized command handling."""
        with self.lock:
            if not (self.armed or self.transition) or self.stop_pending or self.fatal:
                return False
            try:
                if enforce_arm_stamp and self.armed and self.recovery_armed:
                    age = command.receipt_ros_ns - command.stamp_ros_ns
                    if command.stamp_ros_ns > 0 and age >= 0 and command.receipt_monotonic_ns - age < self.armed_at:
                        return False
                due = command.deadline()
                if enforce_arm_stamp and self.armed:
                    issued_ns = command.receipt_monotonic_ns - (command.receipt_ros_ns - command.stamp_ros_ns)
                    if issued_ns < self.armed_at:
                        return False
                require(command.receipt_monotonic_ns >= self.armed_at
                        and command.receipt_monotonic_ns <= self.now(), "COMMAND_RECEIPT_INVALID")
                require(command.stamp_ros_ns > self.command_stamp, "COMMAND_OUT_OF_ORDER")
                if isinstance(command, DirectPwm):
                    require(self.supervised_drive, "DIRECT_PWM_NOT_AUTHORIZED")
                    target = (command.right_pwm, command.left_pwm)
                    require(all(type(v) is int and abs(v) <= 235 for v in target),
                            "DIRECT_PWM_OUT_OF_RANGE")
                    scale = 1.0
                else:
                    if continuation_sign is not None and (command.linear_x or command.angular_z):
                        require(continuation_sign * command.linear_x > 0, "MANEUVER_CONTINUATION_WRONG_DIRECTION")
                    rates = wheel_targets(self.engine.geometry, command.linear_x, command.angular_z)
                    target, scale = firmware_targets(rates, scale_to_limit=self.supervised_drive)

                require(not self.sequence or self.last_direct == isinstance(command, DirectPwm),
                        "CONTROL_MODE_REQUIRES_STOP")
            except (ValueError, OverflowError) as exc:
                self.set_stop_locked(str(exc))
                return False
            self.command_stamp = command.stamp_ros_ns
            if target == (0, 0):
                if not self.supervised_drive:
                    self.set_stop_locked("NAV2_ZERO")  # Keep the qualified motor-off protocol.
                    return True
                if self.transition:
                    # Already stopping for a planned reversal. Zero withdraws
                    # the pending drive, not the live source's authority. Do
                    # not arm for zero or replay a pre-neutral target.
                    self.transition_deadline = due
                    self.pending = None
                    return True
                # Ordinary fresh zero is a CVEL with two Brake outputs, not
                # an operator STOP. The lease and STOP priority remain active.
            if self.transition:
                self.transition_deadline = due
                issued_ns = command.receipt_monotonic_ns - (command.receipt_ros_ns - command.stamp_ros_ns)
                if self.transition_ready_ns is None or issued_ns <= self.transition_ready_ns:
                    return True  # Source still active. This target cannot cross the stop.
            previous = self.pending
            if previous is not None:
                self.superseded += 1
            self.pending = command, due, target, scale
            if self.trace:
                self.trace("mailbox_offer", source_stamp_ns=command.stamp_ros_ns,
                           replaced_stamp_ns=previous[0].stamp_ros_ns if previous else None,
                           source_deadline_ns=due, epoch=self.epoch)
            return True

    def anchor(self, device_ns, resolution_ns=0):
        attempt = self.session.last_attempt
        require(attempt.started_ns is not None and attempt.received_ns is not None
                and 0 <= attempt.received_ns - attempt.started_ns <= MAX_AGE_NS,
                "UART_CLOCK_BRACKET_INVALID")
        bracket = ClockBracket(device_ns, attempt.started_ns, attempt.received_ns, resolution_ns)
        if self.clock is not None and attempt.received_ns - self.clock.received_ns < MAX_AGE_NS:
            old_low, old_high = self.clock.bounds(attempt.received_ns)
            low, high = bracket.bounds(attempt.received_ns)
            require(old_low <= high and low <= old_high, "DEVICE_CLOCK_BRACKETS_DISJOINT")
        self.clock = bracket
        return attempt

    def status(self, *, enforce_epoch=True, allow_fault=False, stop_sent=False):
        code, result = self.request("CSTATUS_V1")
        state = validate_v16_state(code, result, self.boot, self.last_device_ms,
                                   drive_enabled=self.supervised_drive, allow_fault=allow_fault)
        require(type(state.get("arm_ready")) is bool and
                (not state["arm_ready"] or state["mode"] == "STOPPED" and state["encoder_sample_valid"]),
                "ARM_READINESS_INVALID")
        self.last_device_ms = decimal(state, "device_ms")
        attempt = self.anchor(self.last_device_ms * MS, MS - 1)
        direct_fields = (
            "direct_pwm_mode",
            "right_direct_pwm",
            "left_direct_pwm",
        )
        if not self.supervised_drive and not any(
                key in state for key in direct_fields):
            state = dict(state, direct_pwm_mode=False,
                         right_direct_pwm=0, left_direct_pwm=0)

        require(type(state.get("direct_pwm_mode")) is bool,
                "DIRECT_PWM_MODE_INVALID")
        require(self.supervised_drive or not state["direct_pwm_mode"],
                "DIRECT_PWM_NOT_AUTHORIZED")
        direct_targets = (state.get("right_direct_pwm"),
                          state.get("left_direct_pwm"))
        require(all(type(v) is int and abs(v) <= 235 for v in direct_targets),
                "DIRECT_PWM_STATUS_INVALID")
        if state["direct_pwm_mode"]:
            require(state["mode"] == "ARMED"
                    and state["right_target_ticks_s"] == state["left_target_ticks_s"] == 0,
                    "DIRECT_PWM_STATE_INVALID")
        else:
            require(direct_targets == (0, 0), "STALE_DIRECT_PWM")
        if enforce_epoch and self.epoch is not None and state["epoch"] != self.epoch:
            require(self.observe_motion_blocked(state, stop_sent=stop_sent),
                    "CONTINUOUS_EPOCH_CHANGED")
        self.last_status = state
        self.last_status_ns = self.now()
        self.mode = state["mode"]
        if (self.motion_blocked is not None and not self.blocked_settle_recorded
                and state["arm_ready"] and self.quiet_feedback()
                and all(state[f"{side}_applied_mode"] == "COAST"
                        and state[f"{side}_target_ticks_s"] == state[f"{side}_requested_pwm"] == 0
                        for side in ("left", "right"))):
            self.blocked_settle_recorded = True
            self.emit("motion_blocked_settled", state=state)
        self.last_audit_ns = attempt.received_ns
        return state

    def observe_motion_blocked(self, state, *, stop_sent=False):
        reason = state.get("blocked_reason")
        epoch = state.get("blocked_epoch")
        if not (self.manual_recovery and (self.armed or stop_sent)
                and reason in {"BREAKAWAY_NOT_FOUND", "WHEEL_PROGRESS_MISSING"}
                and type(epoch) is int and epoch == self.epoch + (0 if stop_sent else 1)
                and state["epoch"] == epoch + int(stop_sent)
                and state["mode"] in {"BRAKING", "COAST_SETTLING", "STOPPED"}
                and state["last_sequence"] == 0 and decimal(state, "deadline_ms") == 0
                and all(state[f"{side}_{key}"] == 0 for side in ("left", "right")
                        for key in ("target_ticks_s", "requested_pwm", "applied_pwm"))
                and state.get("fault_wheel") in {"LEFT", "RIGHT", "BOTH"}
                and isinstance(state.get("fault_right"), dict)
                and isinstance(state.get("fault_left"), dict)
                and decimal(state, "fault_device_ms") <= decimal(state, "device_ms")):
            return False
        with self.lock:
            self.epoch = state["epoch"]
            self.stop_generation += 1
            self.armed = False
            self.pending = None
            self.transition = False
            self.transition_ready_ns = None
            self.stop_reason = reason
            self.motion_blocked = state
            self.blocked_settle_recorded = False
        self.feedback_ns = None
        self.feedback_stationary = False
        self.totals = None
        self.emit("motion_blocked", reason=reason, state=state)
        return True

    def accepted(self, operation, *args):
        code, body = self.request(operation, *args)
        if code != 202 or body.get("accepted") is not True:
            self.emit("command_refused", attempt=self.session.last_attempt, reply_code=code, reply=body)
            if (self.manual_recovery and self.armed and operation in {"CVEL_V1", "CPWM_DRIVE_V1"}
                    and code == 409 and body.get("reason") == "CONTINUOUS_NOT_ARMED"
                    and body.get("controller_reason") in {"BREAKAWAY_NOT_FOUND", "WHEEL_PROGRESS_MISSING"}):
                self.status()
                if self.motion_blocked is not None:
                    return None
            explanation = [body[key] for key in ("reason", "controller_reason") if isinstance(body.get(key), str)]
            raise ValueError(":".join([f"{operation}_REFUSED", *explanation]))
        return body

    def initialize(self):
        code, result = self.request("STATUS")
        self.boot = validate_v16_status(code, result, build=self.build)
        state = self.status()
        self.manual_recovery = self.manual_recovery and state.get("manual_recovery_v1") is True
        self.epoch = state["epoch"]
        require(self.mode in {"LEGACY", "BRAKING", "COAST_SETTLING", "STOPPED"},
                "CONTROLLER_NOT_DISARMED_AT_START")
        self.claim_attempted = self.mode != "LEGACY"
        return self.boot

    def claim(self):
        require(self.mode == "LEGACY" and self.quiet_feedback(), "CLAIM_REQUIRES_FRESH_QUIET_FEEDBACK")
        self.claim_attempted = True
        now = self.now()
        deadline, _, _ = self.clock.deadline(now, now + LEASE_MS * MS)
        self.accepted("CENTRY_V1", self.boot, self.epoch, deadline)
        self.epoch += 1

    def update_odom(self):
        _, sample = self.request("WHEEL_ENCODERS_V1")
        attempt = self.session.last_attempt
        due_ns = self.next_sample_ns
        self.next_sample_ns = attempt.started_ns + self.period_ns
        require(sample.boot_session_id == self.boot, "BOOT_CHANGED")
        timing = self.timing_check(attempt, self.now())
        previous = self.engine.anchor
        update = self.engine.observe(sample, verified_boot=self.boot, timing_refusal=timing)
        self.emit("sample", attempt=attempt, sample=sample, update=update,
                  sample_interval_us=(sample.sample_monotonic_us - previous.sample_monotonic_us
                                      if previous is not None else None),
                  max_sample_interval_us=self.engine.max_interval_us,
                  uart_elapsed_ns=attempt.received_ns - attempt.started_ns,
                  poll_lateness_ns=max(0, attempt.started_ns - due_ns) if due_ns else None)
        transient = {"SAMPLE_GAP", "DEVICE_SAMPLE_INTERVAL_EXCEEDED", "HOST_TELEMETRY_STALE"}
        require(update.reason in transient | {"BASELINE", "RECOVERY_BASELINE", "VALID"},
                f"ENCODER_ODOMETRY_{update.reason}")
        if self.armed and sample.controller_state != "DRIVING":
            if self.manual_recovery:
                self.status()
            require(not self.armed and self.motion_blocked is not None, "CONTROLLER_ARM_STATE_LOST")
            return  # Fresh post-event feedback must come from a subsequent poll.
        if update.reason in transient:
            # Drop the interval and invalidate all cached feedback. A live
            # goal must stop; subsequent valid samples never rearm it.
            self.feedback_ns = None
            self.feedback_stationary = False
            self.totals = None
            if self.armed or self.transition:
                self.request_stop("ENCODER_ODOMETRY_STALE")
            return
        self.anchor(sample.sample_monotonic_us * 1000)
        counts = sample.right_total_signed_ticks, sample.left_total_signed_ticks
        self.feedback_stationary = counts == self.totals
        self.totals = counts
        if update.estimate is not None:
            self.feedback_ns = attempt.received_ns
            self.publish(update.estimate, attempt.ros_receipt_ns)

    def quiet_feedback(self):
        return (self.feedback_ns is not None and 0 <= self.now() - self.feedback_ns < MAX_AGE_NS
                and self.feedback_stationary)

    def rearm(self, *, transition_state=None, recover_blocked=False, recovery_epoch=None):
        """Explicit firmware arm, including a planned reversal within a live session."""
        with self.lock:
            if transition_state is not None and not self.transition:
                return False
            require(not self.fatal and not self.armed and self.stop_pending is None, "REARM_REFUSED_LOCALLY")
            block = self.motion_blocked
            if recovery_epoch is not None and (block is None or block["blocked_epoch"] != recovery_epoch):
                return False
            if block is not None and (transition_state is not None or not (
                    recover_blocked or recovery_epoch is not None)):
                return False
            generation = self.stop_generation
        state = self.status() if transition_state is None else transition_state
        if self.motion_blocked is not None and state["mode"] in {"BRAKING", "COAST_SETTLING"}:
            return False
        require(state["mode"] == "STOPPED"
                and state["right_target_ticks_s"] == state["left_target_ticks_s"] == 0,
                "REARM_REQUIRES_DISARMED_COAST")
        if self.motion_blocked is not None:
            require(state["right_applied_mode"] == state["left_applied_mode"] == "COAST"
                    and state["right_requested_pwm"] == state["left_requested_pwm"] == 0,
                    "BLOCKED_MOTION_SETTLE_INVALID")
        now = self.now()
        if not state["arm_ready"] or not self.quiet_feedback():
            return False
        with self.lock:
            if transition_state is not None and generation != self.stop_generation:
                return False
            require(generation == self.stop_generation, "REARM_PREEMPTED_BY_STOP")
            valid_until = now + LEASE_MS * MS
            if transition_state is not None:
                if self.pending is None or now >= self.pending[1]:
                    return False
                valid_until = min(valid_until, self.pending[1])
            deadline, _, _ = self.clock.deadline(now, valid_until)
        args = ("MANUAL_RECOVERY",) if self.manual_recovery else ()
        code, reply = self.request("CARM_V1", self.boot, self.epoch, deadline, *args)
        if code == 409 and reply.get("reason") == "CONTINUOUS_GUARD_REFUSED":
            # A wheel can begin rolling between CSTATUS and CARM. Only a
            # same-epoch disarmed readiness change permits another explicit attempt.
            retry_state = self.status()
            if retry_state["mode"] == "STOPPED" and not retry_state["arm_ready"]:
                with self.lock:
                    self.transition_ready_ns = None
                    self.pending = None
                return False
        require(code == 202 and reply.get("accepted") is True, "CARM_V1_REFUSED")
        with self.lock:
            self.epoch += 1
            self.stop_reason = None
            self.motion_blocked = None
            self.armed = True  # If STOP arrived during ARM, it remains pending and wins the next slot.
            self.armed_at = self.now()
            self.recovery_armed = recovery_epoch is not None
            self.sequence = 0
            self.device_deadline = deadline
            self.source_deadline = self.armed_at + MAX_AGE_NS
            self.directions = self.last_targets = (0, 0)
            if transition_state is None or not self.transition:
                self.pending = None
            self.transition = False
        return True

    def progress_reversal(self):
        state = self.status()
        self.transition_poll_ns = self.now() + self.period_ns
        require(state["mode"] in {"BRAKING", "COAST_SETTLING", "STOPPED"}
                and state["reason"] == "STOP_REQUESTED", "REVERSAL_STOP_STATE_LOST")
        with self.lock:
            if not self.transition:
                return
            if not state["arm_ready"] or not self.quiet_feedback():
                self.transition_ready_ns = None
                self.pending = None
                return
            if self.transition_ready_ns is None:
                self.transition_ready_ns = self.now()
                self.pending = None
                return
            if self.pending is None or self.now() >= self.pending[1]:
                return
        if self.rearm(transition_state=state):
            self.emit("reversal_rearmed", epoch=self.epoch, monotonic_ns=self.now())

    def send_stop(self, reason, *, validate_epoch=True):
        with self.lock:
            if self.stopping_reason is None:
                self.begin_stop_locked(reason)
        self.emit("stop_selected", reason=reason, monotonic_ns=self.now())
        response = self.accepted("STOP")
        require(response.get("basis") == "CONTINUOUS_STOP_REQUEST" and response.get("stopped") is False,
                "CONTINUOUS_STOP_ACK_INVALID")
        with self.lock:
            self.armed = False
            self.pending = None
        if validate_epoch:
            self.epoch += 1
        state = self.status(enforce_epoch=validate_epoch, allow_fault=not validate_epoch, stop_sent=validate_epoch)
        braking = state["mode"] == "BRAKING" and state["reason"] == "STOP_REQUESTED"
        latched = not validate_epoch and state["mode"] == "FAULT"
        require((braking or latched)
                and state["right_applied_mode"] == state["left_applied_mode"] == "BRAKE"
                and state["right_target_ticks_s"] == state["left_target_ticks_s"] == 0
                and state["right_requested_pwm"] == state["left_requested_pwm"] == 0
                and state["last_sequence"] == 0
                and decimal(state, "deadline_ms") == 0, "STOP_STATE_NOT_CONFIRMED")
        with self.lock:
            self.epoch = state["epoch"]
            self.stop_reason = reason
            self.stopping_reason = None
        self.emit("stop_observed", reason=reason, state=state)

    def mark_fatal(self):
        with self.lock:
            self.fatal = True
            self.stopping_reason = None
            self.armed = False
            self.pending = None
            self.transition = False
        self.engine.interrupt("UNIFIED_UART_TERMINAL_FAILURE")

    def cleanup(self):
        if not self.claim_attempted:
            return False
        # A partial or late UART response can spoil the first STOP. Retry STOP only.
        for _ in range(2):
            try:
                self.send_stop("FAULT_CLEANUP", validate_epoch=False)
                return True
            except (ValueError, OSError, RuntimeError, KeyboardInterrupt) as exc:
                self.emit("cleanup_error", error=f"{type(exc).__name__}:{exc}")
        return False

    def step(self):
        try:
            self.service()
        except (ValueError, OSError, RuntimeError, KeyboardInterrupt):
            self.mark_fatal()
            raise

    def drive_slot(self, now):
        """Choose within the current host and device horizons under the state lock."""
        upper_ms = self.clock.bounds(now)[1]
        lease_ms = min(self.device_deadline - upper_ms, (self.source_deadline - now) // MS)
        feedback_ms = (self.feedback_ns + MAX_AGE_NS - now) // MS
        audit_ms = (self.last_audit_ns + AUDIT_MAX_AGE_NS - now) // MS
        sample_due = now >= self.next_sample_ns
        if sample_due:
            # A timely target refresh can make room for the due sample. A
            # sample with no room to defer always wins over a fresh target.
            if (self.pending and self.pending[1] > now + TARGET_BUDGET_MS * MS
                    and lease_ms <= ENCODER_BUDGET_MS + TARGET_BUDGET_MS
                    and feedback_ms > TARGET_BUDGET_MS + ENCODER_BUDGET_MS):
                return "TARGET"
            return "ENCODER"

        # Budget the entire serial sequence, including an encoder poll
        # becoming due during the audit, and reserve a target exchange.
        if (self.sequence > 0 and now - self.last_audit_ns >= AUDIT_INTERVAL_NS
                and lease_ms > STATUS_BUDGET_MS + ENCODER_BUDGET_MS + TARGET_BUDGET_MS
                and feedback_ms > STATUS_BUDGET_MS + ENCODER_BUDGET_MS
                and audit_ms > STATUS_BUDGET_MS):
            return "AUDIT"
        if self.pending:
            return "TARGET"
        return None

    def service(self):
        now = self.now()
        with self.lock:
            require(not self.fatal, "RESUME_AFTER_LINK_OR_VALIDATION_FAILURE_FORBIDDEN")
            if self.armed and not self.stop_pending:
                if self.feedback_ns is None or now - self.feedback_ns >= MAX_AGE_NS:
                    self.set_stop_locked("ENCODER_ODOMETRY_STALE")
                elif now >= self.source_deadline or self.clock.bounds(now)[1] >= self.device_deadline:
                    if self.trace:
                        lower, upper = self.clock.bounds(now)
                        self.trace("command_lease_expired", host_ns=now, source_deadline_ns=self.source_deadline,
                                   device_deadline_ms=self.device_deadline, device_lower_ms=lower,
                                   device_upper_ms=upper, epoch=self.epoch, sequence=self.sequence)
                    self.set_stop_locked("COMMAND_LEASE_STALE")
                elif now - self.last_audit_ns >= AUDIT_MAX_AGE_NS:
                    self.set_stop_locked("CONTINUOUS_STATUS_AUDIT_STALE")
            if self.transition and now >= self.transition_deadline:
                self.transition = False
                self.pending = None
                self.stop_reason = "REVERSAL_SOURCE_EXPIRED"
            stop, command, audit = self.stop_pending, None, False
            if not stop and self.armed:
                if self.pending and any(rate * direction < 0
                                        for rate, direction in zip(self.pending[2], self.directions)):
                    stop = REVERSAL_REASON
                    if self.supervised_drive:
                        self.transition = True
                        self.transition_deadline = self.pending[1]
                        self.transition_ready_ns = None
                        self.transition_poll_ns = 0
                else:
                    slot = self.drive_slot(now)
                    audit = slot == "AUDIT"
                    if slot == "TARGET":
                        command, self.pending = self.pending, None
            if stop:
                self.begin_stop_locked(stop)
            reversal_poll = self.transition and now >= self.transition_poll_ns
        # Selection is linearized above. STOP takes the next slot after a frame
        # already selected or in flight; only the ESP32 watchdog covers silence.
        if stop:
            self.send_stop(stop)
        elif command:
            velocity, valid_until, targets, scale = command
            try:
                deadline, lower, upper = self.clock.deadline(self.now(), valid_until)
            except ValueError as exc:
                self.send_stop(str(exc))
                return
            seq = self.sequence + 1
            require(seq < (1 << 32) - 1, "WHEEL_TARGET_SEQUENCE_EXHAUSTED")
            direct = isinstance(velocity, DirectPwm)
            operation = "CPWM_DRIVE_V1" if direct else "CVEL_V1"
            if self.trace:
                self.trace("uart_dispatch", source_stamp_ns=velocity.stamp_ros_ns,
                           boot=self.boot, epoch=self.epoch, sequence=seq, device_deadline_ms=deadline,
                           device_lower_ms=lower, device_upper_ms=upper, source_deadline_ns=valid_until)
            if self.accepted(operation, self.boot, self.epoch, deadline, seq, *targets) is None:
                return
            if self.trace:
                attempt = self.session.last_attempt
                self.trace("esp32_ack", source_stamp_ns=velocity.stamp_ros_ns, boot=self.boot,
                           epoch=self.epoch, sequence=seq, request_id=attempt.request_id,
                           uart_started_ns=attempt.started_ns, uart_ack_ns=attempt.received_ns)
            self.last_direct = direct
            self.sequence = seq
            self.device_deadline = deadline
            self.source_deadline = valid_until
            self.last_targets = targets
            self.directions = tuple(rate if rate else old for rate, old in zip(targets, self.directions))
            attempt = self.session.last_attempt
            self.emit("target_delivered", attempt=attempt, epoch=self.epoch, sequence=seq, targets=targets,
                      source=velocity, rate_scale=scale,
                      target_units="pwm" if direct else "ticks/s", source_deadline_ns=valid_until, device_deadline_ms=deadline,
                      device_lower_ms=lower, device_upper_ms=upper)
        elif now >= self.next_sample_ns:
            self.update_odom()
        elif reversal_poll:
            self.progress_reversal()
        elif self.motion_blocked is not None and now - self.last_audit_ns >= AUDIT_INTERVAL_NS:
            self.status()
        elif audit:
            state = self.status()
            if self.motion_blocked is not None and not self.armed:
                return
            require(state["mode"] == "ARMED" and state["last_sequence"] == self.sequence
                    and decimal(state, "deadline_ms") == self.device_deadline
                    and state["encoder_sample_valid"]
                    and state["direct_pwm_mode"] == self.last_direct
                    and (
                        (state["right_direct_pwm"], state["left_direct_pwm"])
                        if self.last_direct else
                        (state["right_target_ticks_s"], state["left_target_ticks_s"])
                    ) == self.last_targets,
                    "ACTIVE_TARGET_STATUS_MISMATCH")
            self.emit("active_status_verified", state=state)
