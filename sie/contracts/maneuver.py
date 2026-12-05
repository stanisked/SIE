"""Version 1 of the session-local spatial maneuver outcome contract."""

from dataclasses import dataclass
from enum import Enum


class Outcome(str, Enum):
    PLAN_REFUSED = "PLAN_REFUSED"
    CONTROLLER_REFUSED_BEFORE_MOTION = "CONTROLLER_REFUSED_BEFORE_MOTION"
    CONTROLLER_REFUSAL_PROGRESS_UNKNOWN = "CONTROLLER_REFUSAL_PROGRESS_UNKNOWN"
    MOTION_BLOCKED_AFTER_TRACTION = "MOTION_BLOCKED_AFTER_TRACTION"
    INSUFFICIENT_PROGRESS = "INSUFFICIENT_PROGRESS"
    SUCCEEDED = "SUCCEEDED"
    LOCALIZATION_TEMPORARILY_UNAVAILABLE = "LOCALIZATION_TEMPORARILY_UNAVAILABLE"
    CRITICAL_ACTUATOR_FAULT = "CRITICAL_ACTUATOR_FAULT"
    EXECUTION_INTERRUPTED = "EXECUTION_INTERRUPTED"
    ROUTE_UNSUPPORTED = "ROUTE_UNSUPPORTED"
    DEPARTURE_BLOCKED = "DEPARTURE_BLOCKED"


@dataclass(frozen=True)
class StampedPose:
    frame: str
    stamp_ns: int
    se2: tuple[float, float, float]


@dataclass(frozen=True)
class DepartureContext:
    """A modeled sweep with sampled occupancy, not a controller trace."""
    start: StampedPose
    motion: tuple
    observation_stamp_ns: int
    resolution_m: float
    cells: tuple
    footprint: tuple
    continuity: str
    global_support: tuple = ()

    @property
    def support_key(self):
        return self.motion, self.resolution_m, self.cells, self.footprint, self.continuity, self.global_support


@dataclass(frozen=True)
class ManeuverOutcome:
    attempt: int
    capability: str
    outcome: Outcome
    start: StampedPose | None
    goal: tuple
    path: tuple
    departure: DepartureContext | None
    stopped: tuple[StampedPose, ...]
    boot: str | None
    execution_epoch: int | None
    stop_epoch: int | None
    native_result: str
    native_error: int | None
    evidence: tuple
    strategy: str | None = None
    stopped_confirmed: bool = False
    action_terminated: bool | None = None
    accepted_velocity_commands: int | None = None
    continuity: str | None = None
    schema_version: int = 1
