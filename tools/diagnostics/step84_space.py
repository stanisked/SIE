"""Join encoder observations against TF at their original timestamps."""

from collections import deque
from dataclasses import dataclass
import math
from threading import Lock


@dataclass(frozen=True)
class EncoderObservation:
    stamp_ns: int
    wire_start_ns: int
    receipt_ns: int
    odom: tuple
    distance: float
    heading: float


@dataclass(frozen=True)
class PosePair:
    encoder: EncoderObservation
    mapped: tuple
    odom: tuple


@dataclass(frozen=True)
class SpatialSelection:
    pair: PosePair | None
    latest: EncoderObservation | None
    predicate: str | None
    distance_m: float = 0.
    heading_rad: float = 0.

    def evidence(self):
        return {
            "predicate": self.predicate,
            "encoder_stamp_ns": self.latest.stamp_ns if self.latest else None,
            "encoder_receipt_ns": self.latest.receipt_ns if self.latest else None,
            "snapshot_stamp_ns": self.pair.encoder.stamp_ns if self.pair else None,
            "snapshot_receipt_ns": self.pair.encoder.receipt_ns if self.pair else None,
            "distance_since_snapshot_m": self.distance_m,
            "heading_since_snapshot_rad": self.heading_rad,
        }


class CoherentSpatialState:
    """The UART owner supplies feedback, while the ROS thread assembles TF pairs."""

    def __init__(self, max_age_ns):
        self.max_age_ns = max_age_ns
        self.lock = Lock()
        self.samples = deque()
        self.pair = None
        self.generation = 0
        self.writers = {}
        self.last = SpatialSelection(None, None, "ENCODER_UNAVAILABLE")

    def _invalidate_locked(self):
        self.generation += 1
        self.samples.clear()
        self.pair = None

    def invalidate(self):
        with self.lock:
            self._invalidate_locked()

    def observe_writer(self, edge, gid):
        with self.lock:
            previous = self.writers.setdefault(edge, gid)
            if previous != gid:
                self.writers[edge] = gid
                self._invalidate_locked()

    def feedback(self, attempt, update):
        if update.reason != "VALID" or update.estimate is None:
            self.invalidate()
            return
        estimate = update.estimate
        sample = EncoderObservation(attempt.ros_receipt_ns, attempt.started_ns, attempt.received_ns,
                                    (estimate.pose.x, estimate.pose.y, estimate.pose.yaw),
                                    estimate.distance_travelled, estimate.heading_travelled)
        with self.lock:
            if self.samples and sample.stamp_ns <= self.samples[-1].stamp_ns:
                self._invalidate_locked()
            self.samples.append(sample)
            while sample.receipt_ns - self.samples[0].receipt_ns >= self.max_age_ns:
                self.samples.popleft()

    def select(self, ros_now, monotonic_now, lookup, *, authority_valid):
        def fresh(sample):
            return (0 <= ros_now - sample.stamp_ns <= self.max_age_ns
                    and 0 <= monotonic_now - sample.receipt_ns <= self.max_age_ns)

        def finish(pair, latest, reason):
            self.last = SpatialSelection(pair, latest, reason,
                                         latest.distance - pair.encoder.distance if pair else 0.,
                                         latest.heading - pair.encoder.heading if pair else 0.)
            return self.last

        with self.lock:
            generation, samples, previous = self.generation, tuple(self.samples), self.pair
        latest = samples[-1] if samples else None
        if not authority_valid:
            self.invalidate()
            return finish(None, latest, "LOCALIZATION_AUTHORITY_LOST")
        if latest is None:
            return finish(None, None, "ENCODER_UNAVAILABLE")
        if not fresh(latest) and latest.receipt_ns <= monotonic_now:
            return finish(None, latest, "ENCODER_EXPIRED")
        pair = previous if previous is not None and fresh(previous.encoder) else None
        reason = "MAP_TF_UNAVAILABLE"
        for sample in reversed(samples):
            if not fresh(sample):
                continue
            if pair and sample.stamp_ns <= pair.encoder.stamp_ns:
                break
            mapped, odom, failure = lookup(sample.stamp_ns)
            if failure:
                reason = failure
                continue
            if (not math.isclose(math.dist(odom[:2], sample.odom[:2]), 0., abs_tol=1e-7)
                    or abs(math.remainder(odom[2] - sample.odom[2], math.tau)) > 1e-7):
                self.invalidate()
                return finish(None, latest, "ENCODER_ODOM_TF_INCONSISTENT")
            pair = PosePair(sample, mapped, odom)
            break
        with self.lock:
            if generation != self.generation:
                return finish(None, latest, "LOCALIZATION_CONTINUITY_CHANGED")
            self.pair = pair
        if pair is None:
            return finish(None, latest, "SNAPSHOT_EXPIRED" if previous is not None else reason)
        return finish(pair, latest, reason if latest.stamp_ns != pair.encoder.stamp_ns else None)


# Encoder protection envelope already enforced by the deployed controller
# (continuous_wheel_control.h, MAX_WHEEL_RATE_TICKS_S). This is a conservative
# software envelope for observations, not a measured physical stopping limit.
PROTECTED_WHEEL_RATE_TICKS_S = 600


def motion_envelope(selection, body, geometry, now_ns):
    latest = selection.latest
    elapsed = max(0., (now_ns - latest.wire_start_ns) / 1e9)
    unseen = sum(geometry.wheel_displacements(
        PROTECTED_WHEEL_RATE_TICKS_S * elapsed, PROTECTED_WHEEL_RATE_TICKS_S * elapsed))
    return (selection.distance_m + unseen / 2
            + body.radius * (selection.heading_rad + unseen / geometry.track_width_m))
