"""Evidence for planning a fresh recovery goal after a confirmed stop."""

from dataclasses import dataclass


@dataclass(frozen=True)
class StoppedMotionBlock:
    boot_session_id: str
    blocked_epoch: int
    stopped_epoch: int
    reason: str
    wheel: str
    device_ms: int
    minimum_pose_stamp_ns: int
    failed_goal_xy: tuple[float, float]
    prior_start_xy: tuple[float, float] | None = None
