import curses
import math
import signal
import time

from . import qualify_unified as q
from .execution import wheel_targets
from .unified_uart import firmware_targets, DirectPwm

KEY_TIMEOUT = 0.60
OFFER_PERIOD = 1 / 15

DIRECTIONS = {
    curses.KEY_UP: "FORWARD",
    curses.KEY_DOWN: "BACKWARD",
    curses.KEY_LEFT: "ARC_LEFT",
    curses.KEY_RIGHT: "ARC_RIGHT",
    ord("j"): "LEFT",
    ord("J"): "LEFT",
    ord("l"): "RIGHT",
    ord("L"): "RIGHT",
}


def keyboard(screen, owner, spin, ros_now):
    screen.keypad(True)
    screen.nodelay(True)
    curses.noecho()
    curses.set_escdelay(50)

    speed = 0.25
    pwm = 225
    arc_delta = 45
    direct_mode = False

    rates = wheel_targets(owner.engine.geometry, 1.0, 0.0)
    speed_max = math.floor(
        30000 / max(abs(rates.right_ticks_s),
                    abs(rates.left_ticks_s))
    ) / 100

    last_idle_status = 0.0
    direction = None
    last_key = 0.0
    last_offer = 0.0
    last_display = 0.0
    message = "Ready"
    blocked_event = None
    recovery_acknowledged = False

    half_track = owner.engine.geometry.track_width_m / 2

    def read_pwm():
        code, reply = owner.request("CPWM_GET_V1")
        q.require(code == 200 and reply.get("accepted") is True,
                  "PWM_READ_FAILED")
        values = tuple(reply[k] for k in
                       ("start_pwm", "turn_start_pwm", "maximum_pwm"))
        q.require(all(type(v) is int for v in values)
                  and values[2] == 235
                  and 180 <= values[0] <= values[2]
                  and 205 <= values[1] <= values[2],
                  "INVALID_PWM_FEEDBACK")
        return values

    start_pwm, turn_pwm, maximum_pwm = read_pwm()

    def update_pwm(forward, turn):
        state = owner.status()
        if not state["arm_ready"] or not owner.quiet_feedback():
            return False

        now = owner.now()
        deadline, _, _ = owner.clock.deadline(
            now, now + 250_000_000
        )

        code, reply = owner.request(
            "CPWM_SET_V1", owner.boot, owner.epoch,
            deadline, forward, turn
        )

        q.require(code == 202 and reply.get("accepted") is True,
                  "PWM_UPDATE_REFUSED")

        actual = read_pwm()
        q.require(actual == (forward, turn, maximum_pwm),
                  "PWM_READBACK_MISMATCH")

        owner.emit("pwm_config_verified",
                   start_pwm=forward, turn_start_pwm=turn)
        return True

    q.wait_for_quiet(owner, spin)

    if start_pwm != 210:
        q.require(update_pwm(210, turn_pwm),
                  "INITIAL_PWM_CONFIG_REFUSED")
        start_pwm, turn_pwm, maximum_pwm = read_pwm()

    message = "Start PWM verified. Ready."

    def inner_pwm():
        return max(5, pwm - arc_delta) if pwm else 0

    def pwm_targets():
        return {
            "FORWARD": (pwm, pwm),
            "BACKWARD": (-pwm, -pwm),
            "ARC_LEFT": (pwm, inner_pwm()),
            "ARC_RIGHT": (inner_pwm(), pwm),
            "LEFT": (pwm, -pwm),
            "RIGHT": (-pwm, pwm),
            None: (0, 0),
        }[direction]

    def command():
        if direction == "FORWARD":
            return speed, 0.0
        if direction == "BACKWARD":
            return -speed, 0.0
        if direction in ("ARC_LEFT", "ARC_RIGHT"):
            ratio = max(5, 225 - arc_delta) / 225
            outer = speed
            inner = speed * ratio
            linear = (outer + inner) / 2
            angular = (outer - inner) / (2 * half_track)
            return linear, angular if direction == "ARC_LEFT" else -angular
        if direction == "LEFT":
            return 0.0, speed / half_track
        if direction == "RIGHT":
            return 0.0, -speed / half_track
        return 0.0, 0.0

    def stop():
        nonlocal direction, message
        direction = None
        owner.phase = "keyboard_stop"

        if owner.armed or owner.transition:
            owner.request_stop()
            owner.step()
            q.settled(owner, spin)

        curses.flushinp()
        message = "STOPPED"

    while True:
        now = time.monotonic()
        key = screen.getch()

        if key in (ord("q"), ord("Q")):
            stop()
            return

        if key == ord(" "):
            if owner.motion_blocked is not None:
                # The device already initiated STOP. A separate key event
                # distinguishes a new request from repeats of the old key.
                recovery_acknowledged = True
                curses.flushinp()
                message = "Recovery requested. Wait for settle, then choose a direction."
            else:
                stop()

        elif key in (ord("m"), ord("M")):
            if direction is not None or owner.armed or owner.transition:
                stop()
                message = "Stopped. Press M again."
            elif owner.quiet_feedback() and owner.status()["arm_ready"]:
                direct_mode = not direct_mode
                owner.emit("manual_mode_changed", direct_pwm=direct_mode)
                message = "DIRECT PWM" if direct_mode else "SPEED CONTROL"
                curses.flushinp()

        elif key in (ord("+"), ord("=")):
            if direct_mode:
                pwm = min(maximum_pwm, pwm + 5)
            else:
                speed = min(speed_max, round(speed + 0.01, 2))

        elif key in (ord("-"), ord("_")):
            if direct_mode:
                pwm = max(0, pwm - 5)
                if pwm == 0:
                    stop()
            else:
                speed = max(0.0, round(speed - 0.01, 2))
                if speed == 0:
                    stop()

        elif key in (ord("w"), ord("W"), ord("s"), ord("S"),
                     ord("e"), ord("E"), ord("d"), ord("D")):
            if direction is not None or owner.armed or owner.transition:
                stop()
                message = "Stopped. Press PWM key again."
            else:
                k = chr(key).lower()
                f = start_pwm + (5 if k == "w" else -5 if k == "s" else 0)
                t = turn_pwm + (5 if k == "e" else -5 if k == "d" else 0)

                f = max(180, min(maximum_pwm, f))
                t = max(205, min(maximum_pwm, t))

                if update_pwm(f, t):
                    start_pwm, turn_pwm, maximum_pwm = read_pwm()
                    message = "PWM UPDATED AND VERIFIED"
                else:
                    message = "Waiting for stationary feedback"

                curses.flushinp()

        elif key == ord("["):
            arc_delta = max(5, arc_delta - 5)
            message = "Wider arc"
            owner.emit("arc_delta_changed", pwm_delta=arc_delta)

        elif key == ord("]"):
            arc_delta = min(220, arc_delta + 5)
            message = "Tighter arc"
            owner.emit("arc_delta_changed", pwm_delta=arc_delta)

        elif key in DIRECTIONS:
            requested = DIRECTIONS[key]

            if owner.motion_blocked is not None and not recovery_acknowledged:
                message = f"{owner.stop_reason}. Release the key and press Space."
            elif direction is not None and requested != direction:
                forward_group = {"FORWARD", "ARC_LEFT", "ARC_RIGHT"}

                if direction in forward_group and requested in forward_group:
                    direction = requested
                    last_key = now
                    last_offer = 0.0
                    message = "Arc steering"
                    owner.emit("keyboard_direction_changed",
                               direction=direction)
                else:
                    stop()
                    message = "Direction changed. Press key again."

            elif direction == requested:
                last_key = now

            elif (pwm > 0 if direct_mode else speed > 0) and owner.quiet_feedback():
                owner.phase = "keyboard_arm"

                if owner.rearm(recover_blocked=recovery_acknowledged):
                    blocked_event = None
                    recovery_acknowledged = False
                    direction = requested
                    last_key = now
                    last_offer = 0.0
                    owner.phase = "keyboard_motion"
                    owner.emit(
                        "keyboard_motion_requested",
                        direction=direction,
                        speed_m_s=None if direct_mode else speed,
                        direct_pwm=pwm if direct_mode else None
                    )
                    message = "Driving"

            else:
                message = "Waiting for stationary feedback"

        elif key != -1:
            stop()

        now = time.monotonic()

        if direction is not None:
            if not owner.armed:
                raise RuntimeError("UNEXPECTED_DISARM")

            if now - last_key >= KEY_TIMEOUT:
                stop()
                message = "Keyboard released"

            elif now - last_offer >= OFFER_PERIOD:
                if direct_mode:
                    right, left = pwm_targets()
                    stamp = ros_now()
                    request = DirectPwm(
                        right, left, stamp, stamp,
                        time.monotonic_ns()
                    )
                else:
                    v, w = command()
                    request = q.velocity(ros_now, v, w)

                if not owner.offer(request):
                    raise RuntimeError("KEYBOARD_COMMAND_REFUSED")

                last_offer = now

        spin()
        owner.step()

        if owner.motion_blocked is not None and owner.motion_blocked is not blocked_event:
            blocked_event = owner.motion_blocked
            direction = None
            recovery_acknowledged = False
            owner.phase = "keyboard_blocked"
            curses.flushinp()
            message = f"{owner.stop_reason}. Release the key and press Space."

        if direction is None and not owner.armed and now - last_idle_status >= 0.5:
            owner.status()
            last_idle_status = now

        if now - last_display >= 0.10:
            v, w = command()
            rates = wheel_targets(owner.engine.geometry, v, w)
            targets, scale = firmware_targets(
                rates, scale_to_limit=True
            )

            state = owner.last_status
            age = (owner.now() - owner.last_status_ns) / 1e9

            actual_pwm = "Unavailable"
            measured = "Unavailable"
            measured_body = "Unavailable"

            if state is not None and age <= 1.0:
                actual_pwm = (
                    f"R={state['right_applied_pwm']:+d} "
                    f"L={state['left_applied_pwm']:+d}"
                )
                rr = state["right_measured_ticks_s"]
                ll = state["left_measured_ticks_s"]
                g = owner.engine.geometry

                vr = rr * math.pi * g.effective_right_wheel_diameter_m / g.right_encoder_ticks_per_rev
                vl = ll * math.pi * g.effective_left_wheel_diameter_m / g.left_encoder_ticks_per_rev

                measured = f"R={vr:+.3f} L={vl:+.3f} m/s"
                measured_body = (
                    f"v={(vr+vl)/2:+.3f} m/s "
                    f"w={(vr-vl)/g.track_width_m:+.3f} rad/s"
                )

            if direct_mode:
                r, l = pwm_targets()
                requested = f"R={r:+d} L={l:+d} PWM"
            else:
                requested = f"R={targets[0]:+d} L={targets[1]:+d} ticks/s"

            lines = [
                "=== SIE VELOCITY SMOOTH ===",
                f"Arc delta: {arc_delta} PWM [ ]",
                f"Arc PWM:   outer={pwm} inner={inner_pwm()}",
                f"Control:   {'DIRECT PWM' if direct_mode else 'SPEED CONTROL'}",
                f"Drive PWM: {pwm}/{maximum_pwm}  [+/- in DIRECT]",
                f"Applied:   {actual_pwm}",
                f"Measured:  {measured}",
                f"Body:      {measured_body}",
                f"Status age: {age:.2f} s",
                f"Start PWM: {start_pwm}   [W/S]",
                f"Turn PWM:  {turn_pwm}   [E/D]",
                f"Max PWM:   {maximum_pwm}",
                "",
                f"Speed:     {speed:.2f}/{speed_max:.2f} m/s",
                f"Direction: {direction or 'STOP'}",
                "Velocity target: open loop" if direct_mode else f"Linear:    {v:+.3f} m/s",
                "Angular target:  open loop" if direct_mode else f"Angular:   {w:+.3f} rad/s",
                f"Request:   {requested}",
                f"Encoders:  {owner.totals}",
                f"Mode:      {owner.mode}",
                f"State:     {message}",
                "",
                "UP / DOWN    Forward / Backward",
                "LEFT / RIGHT Arc steering",
                "J / L        Pivot",
                "[ / ]        Wider / tighter arc",
                "+ / -        Change speed or PWM",
                "M            Switch control mode",
                "W/S          Forward start PWM",
                "E/D          Turn start PWM",
                "SPACE        STOP / acknowledge blocked motion",
                "Q / Ctrl+C   Exit",
            ]

            screen.erase()
            height, width = screen.getmaxyx()

            for row, line in enumerate(lines[:height-1]):
                screen.addnstr(row, 0, line, max(0, width-1))

            screen.refresh()
            last_display = now

        time.sleep(0.002)


def manual(owner, spin, ros_now):
    owner.manual_recovery = True
    boot = owner.initialize()

    if owner.mode == "LEGACY":
        q.wait_for_quiet(owner, spin)
        owner.claim()

    q.settled(owner, spin)

    print("MANUAL PREFLIGHT: PASS", flush=True)

    q.operator_prepare(
        owner, spin,
        "Keyboard control: connect traction power"
    )

    try:
        curses.wrapper(keyboard, owner, spin, ros_now)
    except curses.error as exc:
        raise RuntimeError("TERMINAL_ERROR") from exc

    print("Session ended. Disconnect traction power.")
    return boot


def terminate(*_):
    raise KeyboardInterrupt("TERMINATED")


if __name__ == "__main__":
    signal.signal(signal.SIGHUP, terminate)
    q.REQUEST_SOURCE = "OPERATOR_KEYBOARD_ARC"
    q.exercise_supervised = manual
    q.summarize_supervised = lambda events: {}
    raise SystemExit(q.main())
