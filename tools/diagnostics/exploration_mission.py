"""Autonomous R38 command provider for the existing Nav2 supervisor."""

from hashlib import sha256
import json
import math

from action_msgs.msg import GoalStatus

from sie.contracts.motion_recovery import StoppedMotionBlock
from sie.decision_engine.engine import approach_signature, arrival_heading, exploration_goal, recovery_goal
from sie.task_evaluator.evaluator import (
    evaluate_exploration, evaluate_recovery, observed_return_cell, recovery_retreat_cell,
)
from nav2_msgs.action import FollowPath

from .step75_6d.local_costmap import TOPIC as LOCAL_COSTMAP
from sie.world_state.updater import WorldStateManager

from .step75_6b.recorded_grid import Grid
from .step77_4_motion import LineCommands, MissionComplete, localization


class ExplorationMission:
    def __init__(self, check, report, *, commands=None, locate=localization, travel_reference=.5,
                 lookahead=.3, approach_distance=.15, journal=None):
        self.check = check
        self.commands = commands if commands is not None else LineCommands(0)
        self.locate = locate
        self.travel_reference = travel_reference
        self.lookahead = lookahead
        self.approach_distance = approach_distance
        self.journal = journal
        self.progress_key = self.progress = None
        self.world = WorldStateManager()
        self.report = report
        self.authorized = False
        self.source = self.grid = self.revision = None
        self.attempted = set()
        self.failed = set()
        self.inflight = None
        self.inflight_start = None
        self.last_successful_start = None
        self.last_status = None
        self.retry_after_stamp = None
        self.goal_map_stamp = None
        self.recovery_goal_epoch = None
        self.blocked_goals = {}
        self.blocked_routes = set()
        self.collision_context = None
        self.failed_approaches = set()
        self.planned_approach = None

    def poll(self):
        self.commands.poll()  # STOP, CANCEL and EOF remain available.

    def read(self, pump, prompt):
        if not self.authorized:
            command = self.commands.read(pump, prompt)
            self.authorized = command == "START"
            return command
        command = None

        def ready():
            nonlocal command
            self.poll()
            command = self.next_goal()
            return command is not None

        while not pump(.2, ready):
            pass
        return command

    def status(self, value):
        self.report["exploration_status"] = value
        if value != self.last_status:
            print(f"Exploration: {value}", flush=True)
            self.last_status = value
            if self.journal is not None:
                self.journal({"event": "EXPLORATION_STATUS", "status": value,
                              "map_stamp_ns": self.grid.stamp if self.grid else None})


    def recovery_epoch(self, pose_stamp_ns):
        block = self.world.stopped_motion_block
        if block is not None and pose_stamp_ns >= block.minimum_pose_stamp_ns:
            return self.recovery_goal_epoch
        return None

    def approach_is_new(self, path, start):
        cost = getattr(self.check, "grids", {}).get(LOCAL_COSTMAP)
        if cost is None:
            self.planned_approach = None
            return True
        # Occupancy changes are evidence. Map/costmap publication stamps
        # alone do not make a failed approach new.
        content = tuple(cost[name] for name in (
            "frame", "resolution_m", "origin_m", "orientation_xyzw", "width", "height", "data"))
        context = self.revision, tuple(start)
        if self.collision_context != context:
            self.collision_context = context
            self.failed_approaches.clear()
        points = [(row.pose.position.x, row.pose.position.y) for row in path.poses]
        self.planned_approach = (sha256(json.dumps(content).encode()).digest(),
                                 approach_signature(points, self.lookahead, self.grid.resolution))
        return self.planned_approach not in self.failed_approaches

    def recovery_path_is_new(self, path):
        if self.world.stopped_motion_block is None:
            return True

        def cells(points):
            route = []
            for point in points:
                cell = self.grid.index(*point)
                if not route or cell != route[-1]:
                    route.append(cell)
            return route

        planned = cells((pose.pose.position.x, pose.pose.position.y) for pose in path.poses)
        return bool(planned) and all(planned != cells(old) for old in self.blocked_routes)

    def next_goal(self):
        self.recovery_goal_epoch = None
        self.world.observe_map(self.check.live_map)
        source = self.world.map_source
        if source is not None and source is not self.source:
            self.source = source
            grid = Grid(source)
            grid.require_axis_aligned_costmap()
            revision = sha256(json.dumps((grid.width, grid.height, grid.resolution,
                                          grid.origin, grid.orientation, grid.data)).encode()).digest()
            if revision != self.revision:
                self.revision = revision
                self.attempted.clear()
                self.failed.clear()
                self.retry_after_stamp = None
                self.last_successful_start = None
            self.grid = grid
        self.world.observe_navigation(self.grid, self.locate(self.check))
        observation = self.world.navigation
        if observation is None:
            reason = ("MAP_UNAVAILABLE" if self.grid is None else
                      getattr(self.check, "localization_unavailable_reason", None) or "LOCALIZATION_UNAVAILABLE")
            self.status(reason)
            return None
        if self.collision_context != (self.revision, observation.pose):
            self.failed_approaches.clear()
        progress_key = self.revision, self.grid.index(*observation.pose[:2])
        if progress_key != self.progress_key:
            self.progress = evaluate_exploration(observation)
            self.progress_key = progress_key
        progress = self.progress
        self.report["exploration_progress"] = {
            "map_stamp_ns": observation.grid.stamp,
            "map_revision_sha256": self.revision.hex(),
            "robot_pose_map": observation.pose,
            "robot_map_cell": progress.start_cell,
            "robot_cell_occupancy": progress.start_occupancy,
            "pose_stamp_ns": observation.pose_stamp_ns,
            "connected_free_cells": progress.reachable_free_cells,
            "frontier_cells": len(progress.frontiers),
            "unknown_cells": progress.unknown_cells,
            "reaches_map_boundary": progress.reaches_map_boundary,
        }
        block = self.world.stopped_motion_block
        if block is not None:
            # During recovery only current observed-free alternatives are
            # considered. A new map stamp alone does not erase blocked goals.
            same_map_goals = {point for point, revision in self.blocked_goals.items()
                              if revision == self.revision}
            evaluated = evaluate_recovery(observation, block)
            if evaluated is None:
                self.status("WAITING_FOR_RECOVERY_LOCALIZATION_OR_OBSERVED_FREE_SPACE")
                return None
            candidate = recovery_goal(
                observation, evaluated, block, self.attempted | same_map_goals,
                travel_reference=self.travel_reference, lookahead=self.lookahead,
                retreat_cell=recovery_retreat_cell(observation, block),
                avoid_failed_goal=block.failed_goal_xy in same_map_goals)
            if candidate is None:
                self.status("WAITING_FOR_ADMISSIBLE_RECOVERY_GOAL")
                return None
            self.recovery_goal_epoch = block.blocked_epoch
            return self.select(candidate, observation, recovery=True)
        if not progress.frontiers and not self.failed_approaches:
            if progress.start_occupancy != 0:
                self.status("NO_FRONTIER_CONFIRMED_FROM_NONFREE_START_CELL")
                return None
            if self.goal_map_stamp is not None and self.grid.stamp <= self.goal_map_stamp:
                self.status("WAITING_FOR_POST_GOAL_MAP_OBSERVATION")
                return None
            if progress.reaches_map_boundary:
                self.status("WAITING_FOR_MAP_COVERAGE_AT_OPEN_BOUNDARY")
                return None
            self.status("NO_FRONTIERS_IN_CONNECTED_OBSERVED_FREE_SPACE")
            raise MissionComplete()
        if self.retry_after_stamp is not None and self.grid.stamp > self.retry_after_stamp:
            self.attempted.difference_update(self.failed)
            self.failed.clear()
            self.retry_after_stamp = None
        repeated = self.failed
        if self.last_successful_start is not None:
            repeated = repeated | {self.last_successful_start}
        candidate = exploration_goal(observation, progress, self.attempted,
                                     travel_reference=self.travel_reference, lookahead=self.lookahead,
                                     recent_approaches=repeated)
        if candidate is None and self.failed_approaches:
            retreat = observed_return_cell(observation, self.last_successful_start)
            if retreat is not None:
                x, y = observation.grid.center(*retreat)
                if (x, y) not in self.attempted:
                    rx, ry, _ = observation.pose
                    return self.select(((x, y, math.atan2(y - ry, x - rx)), None), observation)
        if candidate is None:
            if self.failed and self.retry_after_stamp is None:
                self.retry_after_stamp = self.grid.stamp
            self.status("FRONTIERS_REMAIN_WAITING_FOR_NEW_MAP_OBSERVATION")
            return None
        return self.select(candidate, observation)

    def select(self, candidate, observation, *, recovery=False):
        self.goal_map_stamp = self.grid.stamp
        goal, view = candidate
        self.inflight = goal[:2]
        self.inflight_start = observation.pose[:2]
        self.attempted.add(self.inflight)
        if self.journal is not None:
            row = {"event": "RECOVERY_GOAL_SELECTED" if recovery else "EXPLORATION_GOAL_SELECTED",
                   **self.report["exploration_progress"], "goal": goal,
                   "recovery_epoch": self.recovery_goal_epoch}
            if view is not None:
                row.update(viewpoint_cell=view.cell, frontier_cell=view.frontier,
                           frontier_information_cells=view.information_cells,
                           clearance_cells=view.clearance, frontier_distance_cells=view.frontier_distance)
            else:
                row["recovery_strategy"] = "RETURN_TO_PREVIOUS_OBSERVED_START"
            self.journal(row)
        start_kind = {None: "OUTSIDE_MAP", -1: "UNKNOWN", 0: "FREE"}.get(self.progress.start_occupancy, "OCCUPIED")
        self.status("RECOVERING_MOTION" if recovery else "EXPLORING" if start_kind == "FREE" else
                    f"EXPLORING_FROM_{start_kind}_START_USING_NAV2")
        return "GOAL " + " ".join(map(str, goal))

    def orient_path(self, path):
        points = [(row.pose.position.x, row.pose.position.y) for row in path.poses]
        yaw = arrival_heading(points, self.approach_distance)
        if yaw is not None:
            orientation = path.poses[-1].pose.orientation
            orientation.x = orientation.y = 0.
            orientation.z = math.sin(yaw / 2)
            orientation.w = math.cos(yaw / 2)
        return yaw

    def observe_outcome(self, row):
        event = row["event"]
        if event == "MOTION_BLOCK_STOPPED":
            block, stop = row["block"], row["stop"]
            observation = StoppedMotionBlock(
                block["boot_session_id"], block["blocked_epoch"], stop["epoch"],
                block["blocked_reason"], block["fault_wheel"], int(block["fault_device_ms"]),
                row["pose_after_ns"], tuple(row["goal"][:2]), tuple(row["start"][:2]))
            self.world.observe_stopped_motion_block(observation)
            self.blocked_goals[observation.failed_goal_xy] = self.revision
            self.blocked_routes.add(tuple(row["path_xy"]))
            self.status("MOTION_BLOCK_STOPPED")
        if event == "FOLLOW_PATH_RESULT" and (row.get("action") or {}).get(
                "error_code") == FollowPath.Result.NO_VALID_CONTROL and self.planned_approach is not None:
            self.failed_approaches.add(self.planned_approach)
        if event == "FOLLOW_PATH_RESULT" and row.get("outcome") == "FOLLOW_PATH_SUCCEEDED":
            self.failed_approaches.clear()
            self.last_successful_start = self.inflight_start
            self.world.observe_stopped_motion_block(None)
            self.blocked_goals.clear()
            self.blocked_routes.clear()
        if self.world.stopped_motion_block is not None and (
            event == "GOAL_DEFERRED" and row.get("reason") in {
                "LOCALIZATION_UNAVAILABLE", "NAV2_ACTION_UNAVAILABLE", "RECOVERY_PLAN_CONTEXT_UNAVAILABLE"
            } or event == "FOLLOW_PATH_RESULT" and row.get("outcome") in {
                "RECOVERY_LOCALIZATION_UNAVAILABLE_BEFORE_ARM", "CONTINUOUS_ARM_NOT_READY",
                "FOLLOW_PATH_UNAVAILABLE"
            }
        ):
            self.attempted.discard(self.inflight)
        if event == "GOAL_DEFERRED" or (
            event == "PLAN_RESULT" and (row.get("status"), row.get("error_code")) != (GoalStatus.STATUS_SUCCEEDED, 0)
        ) or (event == "FOLLOW_PATH_RESULT" and row.get("outcome") != "FOLLOW_PATH_SUCCEEDED"):
            self.failed.add(self.inflight)
            self.status(str(row.get("reason") or row.get("outcome") or f"PLAN_ERROR_{row.get('error_code')}"))

    def save_map(self, directory):
        self.world.observe_map(self.check.live_map)
        if self.world.map_source is None:
            return
        target = directory / "unified_occupancy_grid.json"
        temporary = target.with_suffix(".tmp")
        temporary.write_text(json.dumps(self.world.map_source) + "\n")
        temporary.replace(target)
        self.report["mission_map"] = target.name
