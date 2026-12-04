"""Autonomous R38 command provider for the existing Nav2 supervisor."""

from hashlib import sha256
import json
import math

from action_msgs.msg import GoalStatus

from sie.decision_engine.engine import arrival_heading, exploration_goal
from sie.task_evaluator.evaluator import evaluate_exploration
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


    def next_goal(self):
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
        if not progress.frontiers:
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
        if candidate is None:
            if self.failed and self.retry_after_stamp is None:
                self.retry_after_stamp = self.grid.stamp
            self.status("FRONTIERS_REMAIN_WAITING_FOR_NEW_MAP_OBSERVATION")
            return None
        self.goal_map_stamp = self.grid.stamp
        goal, view = candidate
        self.inflight = goal[:2]
        self.inflight_start = observation.pose[:2]
        self.attempted.add(self.inflight)
        if self.journal is not None:
            self.journal({"event": "EXPLORATION_GOAL_SELECTED", **self.report["exploration_progress"],
                          "goal": goal, "viewpoint_cell": view.cell, "frontier_cell": view.frontier,
                          "frontier_information_cells": view.information_cells,
                          "clearance_cells": view.clearance, "frontier_distance_cells": view.frontier_distance})
        start_kind = {None: "OUTSIDE_MAP", -1: "UNKNOWN", 0: "FREE"}.get(progress.start_occupancy, "OCCUPIED")
        self.status("EXPLORING" if start_kind == "FREE" else f"EXPLORING_FROM_{start_kind}_START_USING_NAV2")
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
        if event == "FOLLOW_PATH_RESULT" and row.get("outcome") == "FOLLOW_PATH_SUCCEEDED":
            self.last_successful_start = self.inflight_start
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
