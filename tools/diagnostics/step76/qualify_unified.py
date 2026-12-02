"""Pi Jazzy qualification with live odometry and isolated velocity demand."""
import argparse
from contextlib import ExitStack
from dataclasses import asdict, fields, is_dataclass
import json
import os
from pathlib import Path
import select
import signal
import statistics
import subprocess
from threading import Event, Thread
import sys
import tempfile
import time

from sie_ros2 import wheel_odometry_uart as uart
from sie_ros2.wheel_odometry import WheelGeometry

from .execution import Velocity
from .fixture import ODOMETRY_CONFIG
from .motor_off_v16 import (
    PORT, STATE_DIR, Session, decimal, record, require, sha256, validate_v16_status,
)
from .unified_uart import UnifiedUart

DOMAIN = "199"
FORWARD_PHASE = "concurrent_forward_steering"
ROTATE_PHASE = "explicit_rearm_rotate"
REVERSAL_PHASE = "nav2_wheel_reversal_stop"
STOP_PHASE = "operator_stop_with_pending_target"
MEASURED_PHASES = {FORWARD_PHASE, ROTATE_PHASE, REVERSAL_PHASE, STOP_PHASE}
APPLICATION_SHA256 = "611ac341fab43bcea214bd6b7dcd103d61099a4565eb5206f7131f780e64ec1d"
SUPERVISED_APPLICATION_SHA256 = "55f4c397d019210bbfe1072203dce34e032e27a00ab7785fb73fc9db2fb73e57"  # Bind the actual v16.4 build before the powered retry.
PHYSICAL_WINDOWS = {
    "physical_forward": (1, 1),
    "physical_steering": (1, 1),
    "physical_reversal": (1, -1),
    "watchdog_drive": (1, 1),
}


def drive_until(owner, spin, condition, duration_s, refusal):
    limit = time.monotonic() + duration_s
    while time.monotonic() < limit:
        spin()
        owner.step()
        if condition():
            return
        time.sleep(0.002)
    raise TimeoutError(refusal)


def wait_for_quiet(owner, spin, *, arm=False):
    """Keep reading and publishing while the cart is manually repositioned."""
    while True:
        spin()
        owner.step()
        if owner.quiet_feedback() and (not arm or owner.rearm()):
            return
        time.sleep(0.02)


def settled(owner, spin):
    next_status = 0

    def check():
        nonlocal next_status
        if time.monotonic() < next_status:
            return False
        state = owner.status()
        next_status = time.monotonic() + 0.02
        require(state["right_target_ticks_s"] == state["left_target_ticks_s"] == 0,
                "NONZERO_TARGET_WHILE_STOPPING")
        if state["mode"] == "STOPPED":
            require(state["right_applied_mode"] == state["left_applied_mode"] == "COAST",
                    "SETTLE_INVALID")
            return True
        require(state["mode"] in {"BRAKING", "COAST_SETTLING"}, "SETTLE_UNEXPECTED_MODE")
        return False

    drive_until(owner, spin, check, 1.8, "SETTLE_TIMEOUT")


def velocity(ros_now, v, w):
    stamp = ros_now()
    return Velocity(v, w, stamp, stamp, time.monotonic_ns())


def run_concurrent(owner, spin, ros_now, duration, scenario, *, reversing=False):
    done = Event()
    errors = []

    def source():
        try:
            index = 0
            next_offer = time.monotonic()
            while not done.is_set():
                speed, steer = scenario(index)
                if not owner.offer(velocity(ros_now, speed, steer)):
                    errors.append("SYNTHETIC_OFFER_REFUSED")
                    return
                index += 1
                next_offer += 1 / 15
                if next_offer < time.monotonic():
                    next_offer = time.monotonic()
                done.wait(max(0, next_offer - time.monotonic()))
        except (ValueError, RuntimeError) as exc:
            errors.append(f"{type(exc).__name__}:{exc}")

    stop_at = time.monotonic() + duration
    thread = Thread(target=source, name="sie-synthetic-velocity-source")
    thread.start()
    try:
        def complete():
            require(not errors and (owner.armed or reversing and owner.transition),
                    errors[0] if errors else "UNEXPECTED_AUTOMATIC_STOP")
            return time.monotonic() >= stop_at
        drive_until(owner, spin, complete, duration + 0.50, "CONCURRENT_DEMAND_TIMEOUT")
    finally:
        done.set()
        thread.join(timeout=1)
        require(not thread.is_alive(), "SYNTHETIC_SOURCE_SHUTDOWN_TIMEOUT")


def exercise(owner, spin, ros_now):
    boot = owner.initialize()
    if owner.mode == "LEGACY":
        wait_for_quiet(owner, spin)
        owner.claim()
    settled(owner, spin)
    owner.phase = "await_forward_arm"
    wait_for_quiet(owner, spin, arm=True)
    owner.phase = FORWARD_PHASE
    run_concurrent(owner, spin, ros_now, 5.0, lambda i: (0.15, 0.30 if i % 2 else -0.30))

    # Nav2 rotate-to-heading can reverse a wheel even with body reversing disabled.
    owner.phase = REVERSAL_PHASE
    require(owner.offer(velocity(ros_now, 0.0, 0.4)), "REVERSAL_FIXTURE_OFFER_REFUSED")
    drive_until(owner, spin, lambda: not owner.armed, 1.0, "REVERSAL_STOP_TIMEOUT")
    require(owner.stop_reason == "WHEEL_REVERSAL_REQUIRES_STOP_AND_REARM", "REVERSAL_GUARD_NOT_VERIFIED")
    settled(owner, spin)
    require(not owner.offer(velocity(ros_now, 0.0, 0.4)), "TARGET_RESUMED_WITHOUT_REARM")

    owner.phase = "await_rotation_arm"
    wait_for_quiet(owner, spin, arm=True)
    owner.phase = ROTATE_PHASE
    run_concurrent(owner, spin, ros_now, 2.0, lambda _: (0.0, 0.4))
    owner.phase = STOP_PHASE
    require(owner.offer(velocity(ros_now, 0.0, 0.4)), "PRIORITY_STOP_FIXTURE_OFFER_REFUSED")
    owner.request_stop()
    owner.step()
    require(not owner.armed and owner.stop_reason == "OPERATOR_STOP", "OPERATOR_STOP_PRIORITY_UNVERIFIED")
    settled(owner, spin)
    code, state = owner.request("STATUS")
    validate_v16_status(code, state, boot, build=uart.V16_RELOCATION_BUILD)
    return boot


def operator_prepare(owner, spin, case):
    print(f"{case}: when the area is clear, the observer is ready and the traction cutoff is in reach, "
          "press Enter to authorize this trial. Ctrl+C cancels.", flush=True)
    while True:
        spin()
        owner.step()
        if select.select([sys.stdin], [], [], 0.02)[0]:
            require(sys.stdin.readline() == "\n", "OPERATOR_CANCELLED")
            owner.emit("supervised_arm_requested", case=case, monotonic_ns=time.monotonic_ns())
            return


def observe_watchdog(owner, spin):
    """Deliberately stop sending mutations while continuing encoder odometry."""
    epoch, deadline = owner.epoch, owner.device_deadline
    with owner.lock:
        require(owner.armed and owner.sequence > 0 and not owner.stop_pending
                and owner.last_targets != (0, 0), "WATCHDOG_TRIAL_NEEDS_LIVE_TARGET")
        owner.armed = False
        owner.pending = None
    owner.phase = "watchdog_silence"
    owner.emit("watchdog_refresh_withdrawn", deadline_device_ms=deadline, monotonic_ns=time.monotonic_ns())
    print("WATCHDOG: target refresh stopped.", flush=True)
    next_status = 0

    def check():
        nonlocal next_status
        if time.monotonic() < next_status:
            return False
        state = owner.status(enforce_epoch=False)
        next_status = time.monotonic() + 0.02
        if state["mode"] == "ARMED":
            require(state["epoch"] == epoch and decimal(state, "deadline_ms") == deadline,
                    "WATCHDOG_ARM_EPOCH_OR_LEASE_CHANGED")
            return False
        require(state["epoch"] == epoch + 1 and state["reason"] == "COMMAND_WATCHDOG"
                and decimal(state, "device_ms") >= deadline and decimal(state, "deadline_ms") == 0
                and state["right_target_ticks_s"] == state["left_target_ticks_s"] == 0
                and state["right_applied_mode"] == state["left_applied_mode"] == "BRAKE"
                and state["last_sequence"] == 0, "WATCHDOG_BRAKE_NOT_OBSERVED")
        owner.epoch = state["epoch"]
        owner.emit("watchdog_brake_observed", state=state)
        return True

    drive_until(owner, spin, check, 1.0, "WATCHDOG_OBSERVATION_TIMEOUT")
    settled(owner, spin)


def exercise_supervised(owner, spin, ros_now):
    boot = owner.initialize()
    if owner.mode == "LEGACY":
        wait_for_quiet(owner, spin)
        owner.claim()
    settled(owner, spin)
    owner.phase = "await_supervised_arm"
    operator_prepare(owner, spin, "Forward, steering and STOP")
    wait_for_quiet(owner, spin, arm=True)
    owner.phase = "physical_forward"
    run_concurrent(owner, spin, ros_now, 1.2, lambda _: (0.08, 0.0))
    owner.phase = "physical_steering"
    run_concurrent(owner, spin, ros_now, 1.0, lambda _: (0.08, 0.24))
    owner.phase = "physical_reversal"
    run_concurrent(owner, spin, ros_now, 2.0, lambda _: (0.0, 0.35), reversing=True)
    require(owner.armed and owner.last_targets[0] > 0 > owner.last_targets[1],
            "PLANNED_REVERSAL_TARGET_MISSING")
    owner.phase = "physical_stop"
    print("STOP: priority STOP requested.", flush=True)
    owner.request_stop()
    owner.step()
    require(owner.stop_reason == "OPERATOR_STOP", "OPERATOR_STOP_PRIORITY_UNVERIFIED")
    settled(owner, spin)

    owner.phase = "await_watchdog_arm"
    operator_prepare(owner, spin, "Watchdog stop")
    wait_for_quiet(owner, spin, arm=True)
    owner.phase = "watchdog_drive"
    run_concurrent(owner, spin, ros_now, 1.2, lambda _: (0.08, 0.0))
    observe_watchdog(owner, spin)
    code, state = owner.request("STATUS")
    validate_v16_status(code, state, boot, build=owner.build)
    print("Capture complete. Disconnect traction power.", flush=True)
    return boot


def stats(values, scale):
    return {"count": len(values), "minimum": min(values) / scale if values else None,
            "median": statistics.median(values) / scale if values else None,
            "maximum": max(values) / scale if values else None}


def summarize(events):
    phases = {}
    for phase in (FORWARD_PHASE, ROTATE_PHASE):
        rows = [row for row in events if row["phase"] == phase]
        commands = [row for row in rows if row["event"] == "target_delivered"]
        samples = [row for row in rows if row["event"] == "sample"]
        received = [row["attempt"]["received_ns"] for row in samples]
        embedded = [row["sample"]["sample_monotonic_us"] for row in samples]
        command_receipts = [row["attempt"]["received_ns"] for row in commands]
        active_checks = sum(row["event"] == "active_status_verified" for row in rows)
        require(len(commands) > 1 and len(samples) > 1 and active_checks > 0,
                "CONCURRENT_COMMAND_TELEMETRY_OR_STATUS_EVIDENCE_INCOMPLETE")
        phases[phase] = {
            "commands": len(commands), "encoder_samples": len(samples), "active_status_checks": active_checks,
            "command_ack_rate_hz": (len(commands) - 1) * 1e9 / (command_receipts[-1] - command_receipts[0]),
            "telemetry_rate_hz": (len(samples) - 1) * 1e6 / (embedded[-1] - embedded[0]),
            "offer_to_wire_ms": stats([r["attempt"]["started_ns"] - r["source"]["receipt_monotonic_ns"]
                                       for r in commands], 1e6),
            "command_request_to_ack_ms": stats([r["attempt"]["received_ns"] - r["attempt"]["started_ns"]
                                                for r in commands], 1e6),
            "telemetry_request_to_receipt_ms": stats([r["attempt"]["received_ns"] - r["attempt"]["started_ns"]
                                                      for r in samples], 1e6),
            "telemetry_host_interarrival_ms": stats([b - a for a, b in zip(received, received[1:])], 1e6),
            "telemetry_device_interarrival_ms": stats([b - a for a, b in zip(embedded, embedded[1:])], 1e3),
            "target_sign_pairs": sorted({tuple((value > 0) - (value < 0) for value in r["targets"])
                                         for r in commands}),
        }
    require(phases[FORWARD_PHASE]["target_sign_pairs"] == [(1, 1)]
            and phases[ROTATE_PHASE]["target_sign_pairs"] == [(1, -1)], "TARGET_SIGNS_NOT_QUALIFIED")
    for phase in (REVERSAL_PHASE, STOP_PHASE):
        require(any(row["phase"] == phase and row["event"] == "stop_observed" for row in events)
                and not any(row["phase"] == phase and row["event"] == "target_delivered" for row in events),
                "STOP_PREEMPTION_EVIDENCE_INCOMPLETE")
    return phases


def summarize_supervised(events):
    observations = {}
    for phase, signs in PHYSICAL_WINDOWS.items():
        rows = [r for r in events if r["phase"] == phase]
        if phase == "physical_reversal":
            rearm = next((i for i, row in enumerate(rows) if row["event"] == "reversal_rearmed"), None)
            require(rearm is not None, "REVERSAL_REARM_EVIDENCE_MISSING")
            rows = rows[rearm + 1:]
        samples = [r["sample"] for r in rows if r["event"] == "sample"]
        rates = [[], []]
        for earlier, later in zip(samples, samples[1:]):
            dt = (later["sample_monotonic_us"] - earlier["sample_monotonic_us"]) / 1e6
            for index, key in enumerate(("right_total_signed_ticks", "left_total_signed_ticks")):
                rates[index].append((later[key] - earlier[key]) / dt)
        # A modulating controller need not drive both wheels on the same
        # 100 ms sample or sparse CSTATUS snapshot. Report each response.
        keys = ("right_total_signed_ticks", "left_total_signed_ticks")
        require(len(samples) >= 2, f"ENCODER_RESPONSE_MISSING:{phase}")
        net = [samples[-1][key] - samples[0][key] for key in keys]
        require(all(delta * sign > 0 for delta, sign in zip(net, signs)),
                f"ENCODER_RESPONSE_MISSING:{phase}")
        drive_seen = [any(row["event"] == "active_status_verified"
                          and row["state"][f"{side}_applied_pwm"] * sign > 0 for row in rows)
                      for side, sign in zip(("right", "left"), signs)]
        observations[phase] = {
            "accepted_wheel_targets_ticks_s": sorted({
                tuple(r["targets"]) for r in rows if r["event"] == "target_delivered"
            }),
            "measured_ticks_s": [stats(rate, 1) for rate in rates],
            "net_signed_ticks": net,
            "per_wheel_drive_status_seen": drive_seen,
        }
    return observations


def capture_fault_tail(owner):
    """Raw read-only tail; never feed a latched sample back into accepted odometry."""
    owner.phase = "fault_tail"
    end = time.monotonic() + 1.2  # Existing firmware settle observation window.
    count = 0
    while time.monotonic() < end:
        _, sample = owner.request("WHEEL_ENCODERS_V1")
        require(sample.boot_session_id == owner.boot, "FAULT_TAIL_BOOT_CHANGED")
        owner.emit("raw_fault_tail", sample=sample, attempt=owner.session.last_attempt)
        count += 1
        time.sleep(0.06)
    return count


REQUEST_SOURCE = "SYNTHETIC_NAV2_SHAPED"


def qualify(root, disconnected, *, supervised=False):
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    prefix = "step76_velocity_smooth." if supervised else "step76_3_unified_uart."
    evidence = Path(tempfile.mkdtemp(prefix=prefix, dir=root))
    report = {"result": "BLOCKED", "evidence": str(evidence), "refusals": [],
              "navigation_admitted": False, "powered_motion_authorized": False,
              "physical_stop_verified": False, "request_source": REQUEST_SOURCE,
              "feedback_source": "LIVE_WHEEL_ENCODERS_V1",
              "expected_application_sha256": SUPERVISED_APPLICATION_SHA256 if supervised else APPLICATION_SHA256,
              "supervised_physical_trial": supervised,
              "traction_power_disconnected_operator_attestation": disconnected,
              "odom_publications": 0}
    owner = None
    opened = False
    errors = (OSError, ValueError, RuntimeError, subprocess.SubprocessError, ImportError, KeyboardInterrupt)
    try:
        require(disconnected or supervised, "TRACTION_POWER_DISCONNECT_NOT_CONFIRMED")
        require(not supervised or SUPERVISED_APPLICATION_SHA256 is not None,
                "SUPERVISED_APPLICATION_SHA256_UNBOUND")
        require(not supervised or sys.stdin.isatty(), "SUPERVISED_TRIAL_REQUIRES_OPERATOR_TERMINAL")
        require(os.environ.get("ROS_DOMAIN_ID") == DOMAIN
                and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
                and not any(os.environ.get(key) for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS",
                                                           "ROS_LOCALHOST_ONLY")), "ISOLATED_ROS_REQUIRED")
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.signals import SignalHandlerOptions
        from tf2_ros import TransformBroadcaster
        from sie_ros2.wheel_odometry_node import Covariance, ReceiptClock, ros_messages
        import yaml

        source = Path(__file__).resolve().parents[3]
        config_path = source / ODOMETRY_CONFIG
        config = yaml.safe_load(config_path.read_text())["sie_wheel_odometry"]["ros__parameters"]
        covariance = Covariance(**{field.name: config[field.name] for field in fields(Covariance)})
        geometry = WheelGeometry(**{field.name: config[field.name] for field in fields(WheelGeometry)})
        timing = ReceiptClock(config["max_host_age_s"], config["max_ros_offset_step_s"])
        report.update(odometry_config_sha256=sha256(config_path), wheel_geometry=asdict(geometry),
                      acquisition_hz=config["acquisition_hz"], ros_domain_id=int(DOMAIN),
                      source_commit=os.environ.get("SIE_STEP76_SOURCE_COMMIT"),
                      source_archive_sha256=os.environ.get("SIE_STEP76_ARCHIVE_SHA256"))
        require(config["uart_timeout_s"] == 0.25, "UART_TIMEOUT_CONFIG_MISMATCH")
        events = []
        with ExitStack() as stack:
            stack.enter_context(uart.lease(STATE_DIR / "odom_base_link_authority.lock"))
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            stack.callback(rclpy.try_shutdown)
            node_name = "sie_unified_uart_supervised" if supervised else "sie_unified_uart_motor_off"
            node = rclpy.create_node(node_name, enable_rosout=False)
            stack.callback(node.destroy_node)
            topic_names = {"/odom", "/tf"}
            start = time.monotonic() + 1
            while time.monotonic() < start:
                rclpy.spin_once(node, timeout_sec=0.02)
            require(all(not node.get_publishers_info_by_topic(topic) for topic in topic_names),
                    "FOREIGN_ODOM_OR_TF_AUTHORITY")
            ros_now = lambda: node.get_clock().now().nanoseconds
            pub = node.create_publisher(Odometry, "/odom", 10)
            tf = TransformBroadcaster(node)

            def graph_ready():
                counts = []
                for topic in topic_names:
                    endpoints = node.get_publishers_info_by_topic(topic)
                    require(len(endpoints) <= 1 and all(e.node_name == node.get_name()
                            and e.node_namespace == node.get_namespace() for e in endpoints),
                            "ODOM_OR_TF_AUTHORITY_CHANGED")
                    counts.append(len(endpoints))
                return all(counts)

            discovery_limit = time.monotonic() + 2.0
            while not graph_ready():
                require(time.monotonic() < discovery_limit, "OWN_ODOM_OR_TF_NOT_DISCOVERED")
                rclpy.spin_once(node, timeout_sec=0.02)
            wire = stack.enter_context((evidence / "uart_attempts.jsonl").open("x"))
            journal = stack.enter_context((evidence / "unified_uart.jsonl").open("x"))
            fd = stack.enter_context(uart.open_uart(PORT, STATE_DIR))
            opened = True
            last_graph = 0

            def spin():
                nonlocal last_graph
                rclpy.spin_once(node, timeout_sec=0)
                now = time.monotonic()
                if now - last_graph > 0.25:
                    require(graph_ready(), "OWN_ODOM_OR_TF_DISAPPEARED")
                    last_graph = now

            def emit(event, **details):
                row = {"event": event, "phase": owner.phase,
                       **{k: asdict(v) if is_dataclass(v) else v for k, v in details.items()}}
                record(journal, row)
                measured = PHYSICAL_WINDOWS if supervised else MEASURED_PHASES
                if owner.phase in measured:
                    events.append(row)

            def publish(estimate, stamp):
                require(stamp is not None and time.monotonic_ns() - owner.session.last_attempt.received_ns
                        <= timing.max_age_ns, "ODOMETRY_PUBLICATION_STALE")
                odometry, transform = ros_messages(estimate, stamp, covariance)
                pub.publish(odometry)
                tf.sendTransform(transform)
                report["odom_publications"] += 1

            owner = UnifiedUart(Session(fd, wire, ros_now_ns=ros_now), geometry,
                                acquisition_hz=config["acquisition_hz"],
                                max_interval_us=round(config["max_sample_interval_s"] * 1_000_000),
                                timing_check=timing.check, emit=emit, publish=publish,
                                supervised_drive=supervised)
            try:
                run = exercise_supervised if supervised else exercise
                summarize_run = summarize_supervised if supervised else summarize
                report["boot_session_id"] = run(owner, spin, ros_now)
                report.update(phases=summarize_run(events), final_epoch=owner.epoch,
                              final_mode=owner.mode, superseded_commands=owner.superseded,
                              final_wheel_totals=owner.totals, final_odometry_pose=asdict(owner.engine.pose))
                report["result"] = "CAPTURE_COMPLETE" if supervised else "PASS"
            except errors:
                owner.mark_fatal()
                report["failure_phase"] = owner.phase
                if owner.boot is not None:
                    report["boot_session_id"] = owner.boot
                if owner.claim_attempted:
                    owner.phase = "fault_cleanup"
                    report["cleanup_stop_observed"] = owner.cleanup()
                    if supervised:
                        print("FAULT: disconnect traction power now. No further drive commands.", flush=True)
                        if report["cleanup_stop_observed"]:
                            try:
                                report["raw_fault_tail_samples"] = capture_fault_tail(owner)
                            except errors as tail_error:
                                report["raw_fault_tail_error"] = f"{type(tail_error).__name__}:{tail_error}"
                raise
    except errors as exc:
        report["result"] = "FAIL" if owner is not None and owner.claim_attempted else "BLOCKED"
        report["refusals"].append(f"{type(exc).__name__}:{exc}")
    finally:
        if opened:
            try:
                report["uart_owners_after_close"] = sorted(uart.owners(PORT.resolve(strict=True)))
                require(not report["uart_owners_after_close"], "UART_RELEASE_UNVERIFIED")
            except errors as exc:
                report["result"] = "FAIL"
                report["refusals"].append(f"{type(exc).__name__}:{exc}")
        (evidence / "qualification.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        manifest = evidence / "SHA256SUMS.txt"
        manifest.write_text("".join(f"{sha256(path)}  {path.name}\n" for path in sorted(evidence.iterdir())))
    return {**report, "manifest_sha256": sha256(manifest)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--traction-power-disconnected", action="store_true")
    mode.add_argument("--supervised-powered-test", action="store_true")
    args = parser.parse_args()

    def terminate(*_):
        raise KeyboardInterrupt("SIGTERM")

    signal.signal(signal.SIGTERM, terminate)
    report = qualify(STATE_DIR / "evidence", args.traction_power_disconnected,
                     supervised=args.supervised_powered_test)
    print(json.dumps(report, indent=2))
    return {"PASS": 0, "CAPTURE_COMPLETE": 0, "FAIL": 1, "BLOCKED": 2}[report["result"]]


if __name__ == "__main__":
    raise SystemExit(main())
