"""Autonomous R38 command provider for the existing Nav2 supervisor."""

from hashlib import sha256
from dataclasses import asdict, replace
import json
import math
import time

from action_msgs.msg import GoalStatus

from sie.contracts.maneuver import ManeuverOutcome, Outcome, StampedPose
from sie.contracts.motion_recovery import StoppedMotionBlock
from sie.decision_engine.engine import approach_signature, arrival_heading, exploration_goal, recovery_goal
from sie.task_evaluator.evaluator import (
    failed_departure,
    evaluate_exploration, evaluate_recovery, observed_return_cell, recovery_retreat_cell,
)
from nav2_msgs.action import FollowPath

from .step75_6d.local_costmap import TOPIC as LOCAL_COSTMAP
from sie.world_state.updater import WorldStateManager

from .step75_6b.recorded_grid import Grid, planar_yaw
from .step80_experience import (cost_grid, departure_context, departure_model, pose_of, prefix,
                                relative, sampled_departure_cost, spatial_departure, swept_region, transform)
from rclpy.time import Time
from tf2_ros import TransformException
from .step77_4_motion import LineCommands, MissionComplete, localization
from .step84_strategy import (FrontierInput, FrozenGrid, StrategyInput, compute_strategy, deferred,
                              departure_support, goal_support)


class ExplorationMission:
    def __init__(self, check, report, *, commands=None, locate=localization, travel_reference=.5,
                 lookahead=.3, approach_distance=.15, journal=None, footprint=None, capability="navfn",
                 verified_strategies=None, pose_margin=None, strategy_process=None, native_frontiers=False):
        self.check = check
        self.commands = commands if commands is not None else LineCommands(0)
        self.locate = locate
        self.travel_reference = travel_reference
        self.lookahead = lookahead
        self.approach_distance = approach_distance
        self.journal = journal
        self.footprint, self.capability = footprint, capability
        self.verified_strategies = verified_strategies
        self.pose_margin = pose_margin
        self.rotation_exit = None
        self.native_frontiers = native_frontiers
        self.frontier_cell = None
        self.frontier_retries = {}
        self.frontier_local = None
        self.strategy_process = strategy_process
        self.strategy_generation = 0
        self.strategy_inflight = None
        self.exhausted_strategy = None
        self.attempt_index = 0
        self.selected = None
        self.plan = ()
        self.plan_stamp = None
        self.maneuver_start = None
        self.actual_departure = None
        self.deferred = set()
        self.route_deferrals = set()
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

    def native_departure(self, path, *, history_only=False):
        """Check the near portion of the native path before granting traction."""
        localized = self.locate(self.check)
        if localized is None:
            if not history_only:
                self.record_spatial_refusal("NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE",
                                           getattr(self.check, "localization_unavailable_reason", None))
            return "NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE"
        start, stamp = localized
        stamped = StampedPose("map", stamp, start)
        current = self.strategic_observation(stamped)
        if current is None:
            if not history_only:
                self.record_spatial_refusal("NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE", self.observation_predicate)
            return "NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE"
        local, anchor = current
        if not self.local_costmap_fresh(local) or self.check.live_map is None:
            if not history_only:
                self.record_spatial_refusal("NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE",
                                           self.obstacle_predicate or "MAP_UNAVAILABLE", local=local)
            return "NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE"

        route = [start]
        for row in path.poses:
            x, y, _ = pose_of(row.pose)
            old_x, old_y, _ = route[-1]
            if (x, y) != (old_x, old_y):
                heading = math.atan2(y - old_y, x - old_x)
                if len(route) == 1:
                    route.append((old_x, old_y, heading))
                route.append((x, y, heading))
        route = prefix(route, self.lookahead, self.footprint.radius)
        odom = [transform(anchor.se2, relative(start, point)) for point in route]
        self.actual_departure = departure_context(local, anchor, odom, self.footprint, self.continuity())
        live = Grid(self.check.live_map)
        live.require_axis_aligned_costmap()
        self.actual_departure = replace(self.actual_departure, global_support=self.global_support(route, grid=live))
        if failed_departure(self.actual_departure, self.world.maneuvers):
            return "APPROACH_REPEATS_FAILED_DEPARTURE"
        if history_only:
            return None

        scan_stamp = self.current_obstacle_stamp(local) if self.pose_margin is not None else None
        verdict = self.evaluate_departure(live, local, stamped, anchor, route, scan_stamp,
                                          initial_unknown=self.stopped_departure_supported())
        hits = {key: verdict[key] for key in ("global", "local")}
        self.report["maneuver_departure"] = dict(
            stamp_ns=anchor.stamp_ns, map_stamp_ns=live.stamp, local_stamp_ns=local.stamp,
            scan_stamp_ns=scan_stamp, hits=hits)
        return "NATIVE_DEPARTURE_BLOCKED" if any(hits.values()) else None

    def approach_is_new(self, path, start):
        cost = getattr(self.check, "grids", {}).get(LOCAL_COSTMAP)
        if self.footprint is not None:
            current = self.strategic_observation(self.maneuver_start)
            if current is None:
                self.actual_departure = None
                return True  # Native Nav2 remains responsible for this plan.
            grid, anchor = current
            points = [pose_of(row.pose) for row in path.poses]
            if self.capability == "navfn":
                route = departure_model(start, [p[:2] for p in points],
                                        self.lookahead, self.footprint.radius)
            else:
                route = prefix([start, *points], self.lookahead, self.footprint.radius)
            odom = [transform(anchor.se2, relative(start, point)) for point in route]
            self.actual_departure = departure_context(
                grid, anchor, odom, self.footprint, self.continuity())
            if self.capability == "lattice":
                self.actual_departure = replace(self.actual_departure, global_support=self.global_support(route))
            return not failed_departure(self.actual_departure, self.world.maneuvers)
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
                if self.native_frontiers:
                    for goal, (context, _) in tuple(self.frontier_retries.items()):
                        if context is not None and any(grid.cell(*grid.index(*point)) != value
                                                       for point, value in context.global_support):
                            self.attempted.discard(goal)
                            del self.frontier_retries[goal]
                else:
                    self.attempted.clear()
                self.failed.clear()
                self.retry_after_stamp = None
                self.last_successful_start = None
                self.deferred.clear()
            self.grid = FrozenGrid.from_grid(grid) if self.strategy_process is not None else grid
        self.world.observe_navigation(self.grid, self.locate(self.check))
        observation = self.world.navigation
        if observation is None:
            reason = ("MAP_UNAVAILABLE" if self.grid is None else
                      getattr(self.check, "localization_unavailable_reason", None) or "LOCALIZATION_UNAVAILABLE")
            self.status(reason)
            return None
        if self.native_frontiers:
            return self.next_frontier(observation)
        if self.collision_context != (self.revision, observation.pose):
            self.failed_approaches.clear()
        progress_key = self.revision, self.grid.index(*observation.pose[:2])
        if progress_key != self.progress_key:
            self.progress = evaluate_exploration(observation)
            self.progress_key = progress_key
        progress = self.progress
        self.report_progress(observation, progress)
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
            if self.footprint is not None:
                self.recovery_goal_epoch = block.blocked_epoch
                return self.choose_strategy(observation, evaluated, recovery=True,
                                            blocked_goals=same_map_goals)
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
        if self.footprint is not None and (progress.frontiers or progress.start_occupancy != 0):
            return self.choose_strategy(observation, progress)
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

    def report_progress(self, observation, progress):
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

    def next_frontier(self, observation):
        cell = observation.grid.index(*observation.pose[:2])
        if cell != self.frontier_cell:
            self.frontier_cell = cell
            self.attempted.clear()
            self.frontier_retries.clear()
        authority = self.strategy_authority()
        if authority is None:
            self.status("WAITING_FOR_FRONTIER_EXECUTION_AUTHORITY")
            return None
        block = self.world.stopped_motion_block
        if block is not None and observation.pose_stamp_ns < block.minimum_pose_stamp_ns:
            self.status("WAITING_FOR_FRESH_RECOVERY_POSE")
            return None
        raw = getattr(self.check, "grids", {}).get(LOCAL_COSTMAP)
        if self.frontier_retries and raw is not None and raw is not self.frontier_local:
            self.frontier_local = raw
            local = cost_grid(raw)
            for goal, (context, previous_stamp) in tuple(self.frontier_retries.items()):
                if local.stamp > previous_stamp and self.local_costmap_fresh(local) and (
                        context is None or any(sampled_departure_cost(local, cell, context.resolution_m) != value
                                               for cell, value in context.cells)):
                    self.attempted.discard(goal)
                    del self.frontier_retries[goal]
        work = FrontierInput(observation, self.revision, self.continuity(), authority, self.world.maneuvers,
                             frozenset(self.attempted), block, self.footprint.radius,
                             self.travel_reference, self.lookahead)
        key = work.key()
        result = self.strategy_process.poll()
        if result is None:
            if self.strategy_inflight is None and self.exhausted_strategy != key:
                self.strategy_process.submit(work)
                self.strategy_inflight = key
            return None
        submitted, self.strategy_inflight = self.strategy_inflight, None
        if submitted != key:
            return None
        self.progress, candidate = result
        self.report_progress(observation, self.progress)
        if candidate is not None:
            if block is not None:
                self.recovery_goal_epoch = block.blocked_epoch
            return self.select(candidate, observation, recovery=block is not None)

        self.exhausted_strategy = key
        if block is not None:
            self.status("WAITING_FOR_ADMISSIBLE_RECOVERY_GOAL")
        elif self.progress.start_occupancy != 0:
            self.status("NO_FRONTIER_CONFIRMED_FROM_NONFREE_START_CELL")
        elif self.progress.frontiers:
            self.status("FRONTIER_CANDIDATES_EXHAUSTED_FOR_CURRENT_OBSERVATIONS")
        elif self.progress.reaches_map_boundary:
            self.status("WAITING_FOR_MAP_COVERAGE_AT_OPEN_BOUNDARY")
        elif self.goal_map_stamp is not None and self.grid.stamp <= self.goal_map_stamp:
            self.exhausted_strategy = None
            self.status("WAITING_FOR_POST_GOAL_MAP_OBSERVATION")
        elif self.progress.reachable_free_cells != self.grid.data.count(0):
            self.status("WAITING_FOR_ACCESS_TO_DISCONNECTED_OBSERVED_SPACE")
        else:
            self.status("NO_FRONTIERS_IN_CONNECTED_OBSERVED_FREE_SPACE")
            raise MissionComplete()
        return None

    def select(self, candidate, observation, *, recovery=False):
        self.attempt_index += 1
        self.plan = ()
        self.plan_stamp = None
        self.actual_departure = None
        self.maneuver_start = StampedPose("map", observation.pose_stamp_ns, observation.pose)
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
        if self.capability != "navfn":
            return None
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
        if self.footprint is not None:
            self.record_maneuver(row)
        if (self.native_frontiers and event == "PLAN_RESULT"
                and (row.get("status"), row.get("error_code")) != (GoalStatus.STATUS_SUCCEEDED, 0)):
            # Persistent plan refusals are matched to their observed goal
            # neighborhood by the selector. A changed neighborhood can retry.
            self.attempted.discard(self.inflight)
        if self.native_frontiers and event in {"FOLLOW_PATH_RESULT", "GOAL_DEFERRED"}:
            raw = getattr(self.check, "grids", {}).get(LOCAL_COSTMAP)
            stamp = raw["stamp_ns"] if raw else 0
            native = row.get("outcome") or row.get("reason")
            action_code = (row.get("action") or {}).get("error_code")
            if native == "NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE":
                self.frontier_retries[self.inflight] = (None, stamp)
            elif native in {"NATIVE_DEPARTURE_BLOCKED", "APPROACH_REPEATS_FAILED_DEPARTURE", "MOTION_BLOCKED"} or (
                    native == "FOLLOW_PATH_FAILED" and action_code == FollowPath.Result.NO_VALID_CONTROL):
                if self.actual_departure is not None:
                    self.frontier_retries[self.inflight] = (self.actual_departure, stamp)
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
        if (event == "FOLLOW_PATH_RESULT" and row.get("outcome") == "FOLLOW_PATH_FAILED"
                and (row.get("action") or {}).get("error_code") == FollowPath.Result.NO_VALID_CONTROL
                and self.planned_approach is not None):
            self.failed_approaches.add(self.planned_approach)
        if event == "FOLLOW_PATH_RESULT" and row.get("outcome") in {"FOLLOW_PATH_SUCCEEDED", "MANEUVER_ROUTE_COMPLETED_AFTER_STOP"}:
            self.failed_approaches.clear()
            self.last_successful_start = self.inflight_start
            self.world.observe_stopped_motion_block(None)
            self.blocked_goals.clear()
            self.blocked_routes.clear()
        if (self.native_frontiers or self.world.stopped_motion_block is not None) and (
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
        ) or (event == "FOLLOW_PATH_RESULT" and row.get("outcome") not in {"FOLLOW_PATH_SUCCEEDED", "MANEUVER_ROUTE_COMPLETED_AFTER_STOP"}):
            self.failed.add(self.inflight)
            self.status(str(row.get("reason") or row.get("outcome") or f"PLAN_ERROR_{row.get('error_code')}"))

    def continuity(self):
        return f'{self.report.get("boot_session_id")}:{self.report.get("odometry_continuity_epoch", 0)}'

    def strategic_observation(self, observed):
        self.observation_predicate = None
        raw = getattr(self.check, "grids", {}).get(LOCAL_COSTMAP)
        if observed is None or raw is None or raw["frame"] != "odom" or not self.report.get("boot_session_id"):
            self.observation_predicate = (
                "MAP_POSE_UNAVAILABLE" if observed is None else "LOCAL_COSTMAP_UNAVAILABLE" if raw is None
                else "LOCAL_COSTMAP_FRAME_MISMATCH" if raw["frame"] != "odom" else "BOOT_UNAVAILABLE")
            return None
        spatial = getattr(self.check, "coherent_spatial", None)
        if spatial is not None:
            pair = spatial.last.pair
            if pair is None or pair.encoder.stamp_ns != observed.stamp_ns:
                self.observation_predicate = "COHERENT_POSE_TIMESTAMP_MISMATCH"
                return None
            try:
                local = cost_grid(raw)
            except ValueError:
                self.observation_predicate = "LOCAL_COSTMAP_GEOMETRY_INVALID"
                return None
            return local, StampedPose("odom", observed.stamp_ns, pair.odom)
        try:
            row = self.check.tf_buffer.lookup_transform(
                "odom", "base_link", Time(nanoseconds=observed.stamp_ns))
            vector, q = row.transform.translation, row.transform.rotation
            pose = (vector.x, vector.y, planar_yaw((q.x, q.y, q.z, q.w)))
            return cost_grid(raw), StampedPose("odom", observed.stamp_ns, pose)
        except TransformException:
            self.observation_predicate = "ODOM_TF_UNAVAILABLE"
        except ValueError:
            self.observation_predicate = "LOCAL_COSTMAP_GEOMETRY_INVALID"
        return None

    def global_support(self, route, *, grid=None):
        grid = self.grid if grid is None else grid
        return tuple(sorted((tuple(round(value, 6) for value in grid.center(*cell)), grid.cell(*cell))
                            for cell in swept_region(grid, route, self.footprint)))

    def local_costmap_fresh(self, local):
        from .step75_6e.controller import COSTMAP_MAX_AGE_S

        self.obstacle_predicate = None
        receipt = getattr(self.check, "grid_receipt_s", {}).get(LOCAL_COSTMAP)
        now = self.check.get_clock().now().nanoseconds
        if not 0 <= now - local.stamp <= COSTMAP_MAX_AGE_S * 1e9:
            self.obstacle_predicate = "LOCAL_COSTMAP_STAMP_EXPIRED"
        elif receipt is None or not 0 <= time.monotonic() - receipt <= COSTMAP_MAX_AGE_S:
            self.obstacle_predicate = "LOCAL_COSTMAP_RECEIPT_EXPIRED"
        return self.obstacle_predicate is None

    def current_obstacle_stamp(self, local):
        from .step75_6e.controller import INPUT_MAX_AGE_S

        self.checked_scan_stamp = None
        if not self.local_costmap_fresh(local):
            return None
        now = self.check.get_clock().now().nanoseconds
        monotonic = time.monotonic_ns()
        receipt = self.check.grid_receipt_s[LOCAL_COSTMAP]
        direct = getattr(self.check, "coherent_spatial", None) is not None
        self.obstacle_predicate = "SCAN_UNAVAILABLE"
        for stamp, scan in reversed(self.check.scans.items()):
            if self.checked_scan_stamp is None:
                self.checked_scan_stamp = stamp
            if not (0 <= now - stamp <= INPUT_MAX_AGE_S * 1e9
                    and 0 <= monotonic - scan["receipt_monotonic_ns"] <= INPUT_MAX_AGE_S * 1e9):
                if self.obstacle_predicate == "SCAN_UNAVAILABLE":
                    self.obstacle_predicate = "SCAN_EXPIRED"
                if now - stamp > INPUT_MAX_AGE_S * 1e9:
                    break
                continue
            if stamp > local.stamp:
                self.obstacle_predicate = "SCAN_NEWER_THAN_COSTMAP"
                continue
            # The live exact lookup preserves the independent obstacle check.
            # An optional diagnostic timeout or callback receipt ordering cannot
            # establish whether Nav2 processed this raw scan.
            if direct:
                available = self.check.tf_buffer.can_transform("odom", "ld19_sensor", Time(nanoseconds=stamp))
            else:
                available = scan["input_tf"] == "AVAILABLE" and scan["receipt_monotonic_ns"] / 1e9 <= receipt
            if available:
                self.obstacle_predicate = None
                return stamp
            self.obstacle_predicate = "SCAN_TIME_ODOM_TF_UNAVAILABLE"
        return None

    def record_spatial_refusal(self, reason, predicate, *, local=None, stamped=None, phase="maneuver"):
        spatial = getattr(self.check, "coherent_spatial", None)
        if spatial is None:
            return None
        raw = getattr(self.check, "grids", {}).get(LOCAL_COSTMAP) or {}
        fields = spatial.last.evidence()
        fields["localization_predicate"] = fields.pop("predicate")
        scan_stamp = getattr(self, "checked_scan_stamp", None)
        scan = self.check.scans.get(scan_stamp, {})
        fields.update(
            predicate=predicate, stamp_ns=stamped.stamp_ns if stamped else None,
            local_stamp_ns=local.stamp if local else raw.get("stamp_ns"),
            local_receipt_monotonic_s=self.check.grid_receipt_s.get(LOCAL_COSTMAP),
            scan_stamp_ns=scan_stamp, scan_receipt_monotonic_ns=scan.get("receipt_monotonic_ns"),
            map_stamp_ns=(self.check.live_map or {}).get("header_stamp_ns"))
        key = phase, reason, predicate, fields["encoder_stamp_ns"], fields["local_stamp_ns"], scan_stamp
        if key != getattr(self, "last_spatial_refusal", None) and self.journal is not None:
            try:
                self.journal({"event": "SPATIAL_SUPPORT_UNAVAILABLE", "phase": phase, "reason": reason, **fields})
            except (OSError, ValueError, TypeError) as exc:
                self.report["spatial_experience_evidence_error"] = str(exc)
            self.last_spatial_refusal = key
        return fields

    def departure_failure(self, reason, predicate, *, local=None, stamped=None):
        self.report["maneuver_departure"] = self.record_spatial_refusal(
            reason, predicate, local=local, stamped=stamped)
        return reason

    def stopped_departure_supported(self):
        owner = getattr(self.check, "uart_worker", None)
        return (self.pose_margin is not None and owner is not None and owner.mode in {"LEGACY", "STOPPED"}
                and not owner.armed and not owner.transition and owner.quiet_feedback())

    def evaluate_departure(self, grid, local, start, anchor, route, scan_stamp, *,
                           initial_unknown=None, initial_origin=None, initial_boundary=(), boundary_vacated=(), motion_margin=0.):
        odom = [transform(anchor.se2, relative(start.se2, point)) for point in route]
        return spatial_departure(self.footprint, grid, local, route, odom,
                                 margin=self.pose_margin or 0., carried_motion=motion_margin,
                                 initial_unknown=initial_unknown if scan_stamp is not None else None,
                                 initial_origin=initial_origin, initial_boundary=initial_boundary,
                                 boundary_vacated=boundary_vacated)

    def maneuver_departure(self, part, expected, stopped_stamp, tolerances):
        from .step75_6e.controller import COSTMAP_MAX_AGE_S
        from .step81_route import rotation_target
        from .step84_space import motion_envelope

        # A previous goal's departure record cannot describe a refusal before
        # this invocation assembled its observation.
        self.report["maneuver_departure"] = None
        self.checked_scan_stamp = None
        localized = self.locate(self.check)
        if localized is None:
            self.rotation_exit = None
            return self.departure_failure("MANEUVER_LOCALIZATION_UNAVAILABLE",
                                          getattr(self.check, "localization_unavailable_reason", None))
        stamped = StampedPose("map", localized[1], localized[0])
        if expected is not None and (math.dist(stamped.se2[:2], expected[:2]) > tolerances[0]
                or abs(math.remainder(stamped.se2[2] - expected[2], math.tau)) > tolerances[1]):
            return self.departure_failure("MANEUVER_LOCALIZATION_CHANGED", "PLANNED_POSE_CHANGED", stamped=stamped)
        current = self.strategic_observation(stamped)
        if current is None:
            self.rotation_exit = None
            return self.departure_failure("MANEUVER_OBSERVATION_UNAVAILABLE",
                                          self.observation_predicate, stamped=stamped)
        local, anchor = current
        now = self.check.get_clock().now().nanoseconds
        if (not 0 <= now - local.stamp <= COSTMAP_MAX_AGE_S * 1e9
                or stopped_stamp is not None and local.stamp <= stopped_stamp):
            self.rotation_exit = None
            predicate = ("LOCAL_COSTMAP_PRECEDES_STOP" if stopped_stamp is not None and local.stamp <= stopped_stamp
                         else "LOCAL_COSTMAP_STAMP_EXPIRED")
            return self.departure_failure("MANEUVER_OBSERVATION_UNAVAILABLE", predicate, local=local, stamped=stamped)
        if self.check.live_map is None:
            return self.departure_failure("MANEUVER_OBSERVATION_UNAVAILABLE", "MAP_UNAVAILABLE", local=local, stamped=stamped)
        live = Grid(self.check.live_map)
        live.require_axis_aligned_costmap()
        points = [pose_of(p.pose) for p in part.path.poses]
        rotating = part.direction == "ROTATION"
        scan_stamp = self.current_obstacle_stamp(local) if rotating or self.pose_margin is not None else None
        if rotating and scan_stamp is None:
            self.rotation_exit = None
            return self.departure_failure("MANEUVER_OBSERVATION_UNAVAILABLE",
                                          self.obstacle_predicate, local=local, stamped=stamped)
        initial = self.stopped_departure_supported()
        spatial = getattr(self.check, "coherent_spatial", None)
        motion_margin = 0.
        if spatial is not None and rotating and expected is None:
            worker = self.check.uart_worker
            selection = spatial.last
            if (worker.armed or worker.transition) and selection.pair.encoder != selection.latest:
                motion_margin = motion_envelope(selection, self.footprint, worker.engine.geometry, time.monotonic_ns())
        origin = None
        boundary = vacated = ()
        if rotating:
            frame = (live.origin, live.orientation, live.resolution, self.continuity())
            if expected is not None:
                self.rotation_exit = None
            else:
                initial = None
                if self.rotation_exit is not None:
                    old_frame, origin_map, origin_odom, old_map, old_odom, remaining, origin, boundary, vacated = self.rotation_exit
                    # A map correction can change which global cells belong to
                    # the original body. Keep the exception only if continuous
                    # odometry and the current map pose still agree.
                    projected = transform(origin_map.se2, relative(origin_odom.se2, anchor.se2))
                    correction = (math.dist(projected[:2], stamped.se2[:2]) + self.footprint.radius
                                  * abs(math.remainder(projected[2] - stamped.se2[2], math.tau)))
                    if frame == old_frame and correction <= (self.pose_margin or 0.):
                        progress = self.evaluate_departure(live, local, old_map, old_odom,
                                                           (old_map.se2, stamped.se2), scan_stamp,
                                                           initial_unknown=remaining, initial_origin=origin, initial_boundary=boundary,
                                                           boundary_vacated=vacated)
                        if progress["global"] is None and progress["local"] is None:
                            initial = progress["remaining"]
                            vacated = progress["boundary_vacated"]
            route = (stamped.se2, rotation_target(stamped.se2, part))
        else:
            self.rotation_exit = None
            route = prefix([stamped.se2, *points], self.lookahead, self.footprint.radius)

        verdict = self.evaluate_departure(live, local, stamped, anchor, route, scan_stamp,
                                          initial_unknown=initial, initial_origin=origin, initial_boundary=boundary,
                                          boundary_vacated=vacated, motion_margin=motion_margin)
        hits = {key: verdict[key] for key in ("global", "local")}
        if rotating and not any(hits.values()):
            # Only actual movement may retire an eligible cell. Do not retire
            # cells merely because a future portion of the requested Spin exits.
            origin = frozenset(verdict["initial_unknown"])
            remaining = origin if initial is True else initial or frozenset()
            origin_map, origin_odom = self.rotation_exit[1:3] if self.rotation_exit else (stamped, anchor)
            self.rotation_exit = (frame, origin_map, origin_odom, stamped, anchor, remaining, origin,
                                  frozenset(verdict["initial_boundary"]), frozenset(vacated))
        self.report["maneuver_departure"] = dict(
            stamp_ns=stamped.stamp_ns, map_pose=stamped.se2, odom_pose=anchor.se2,
            map_stamp_ns=live.stamp, local_stamp_ns=local.stamp, scan_stamp_ns=scan_stamp,
            footprint_margin_m=self.pose_margin, motion_margin_m=motion_margin,
            initial_unknown=verdict.get("initial_unknown", []),
            initial_boundary=verdict.get("initial_boundary", []), hits=hits)
        local_hit = hits["local"] or {}
        if ((hits["global"] and hits["global"]["reason"] == "INITIAL_FOOTPRINT_SUPPORT")
                or local_hit.get("reason") == "INITIAL_FOOTPRINT_SUPPORT"):
            if scan_stamp is None and self.pose_margin is not None:
                details = self.record_spatial_refusal(
                    "MANEUVER_OBSERVATION_UNAVAILABLE", self.obstacle_predicate, local=local, stamped=stamped)
                if details is not None:
                    self.report["maneuver_departure"].update(details)
                return "MANEUVER_OBSERVATION_UNAVAILABLE"
            return "MANEUVER_INITIAL_FOOTPRINT_SUPPORT_UNVERIFIED"
        return "MANEUVER_DEPARTURE_BLOCKED" if any(hits.values()) else None

    def strategy_authority(self):
        owner = getattr(self.check, "uart_worker", None)
        if self.strategy_process is not None:
            with owner.lock:
                if (owner.failure or owner.fatal or owner.armed or owner.transition
                        or owner.stop_pending is not None or owner.stopping_reason is not None):
                    return None
                return (owner.boot, owner.epoch, owner.stop_generation, owner.mode, self.recovery_goal_epoch,
                        self.check.coherent_spatial.generation)
        return ()

    def strategy_input(self, observation, recovery, blocked_goals):
        start = StampedPose("map", observation.pose_stamp_ns, observation.pose)
        current = self.strategic_observation(start)
        authority = self.strategy_authority()
        if current is None or authority is None or getattr(self.check, "failure", None):
            self.record_spatial_refusal(
                "WAITING_FOR_DEPARTURE_OBSERVATION",
                self.observation_predicate or "STRATEGY_AUTHORITY_UNAVAILABLE", stamped=start, phase="strategy")
            return None
        local, anchor = current
        scan_stamp = self.current_obstacle_stamp(local) if self.pose_margin is not None else None
        if self.strategy_process is not None and not self.local_costmap_fresh(local):
            self.record_spatial_refusal(
                "WAITING_FOR_DEPARTURE_OBSERVATION", self.obstacle_predicate,
                local=local, stamped=start, phase="strategy")
            return None
        return StrategyInput(
            self.strategy_generation, self.revision, FrozenGrid.from_grid(observation.grid),
            FrozenGrid.from_grid(local), start, anchor, self.continuity(), authority,
            self.world.maneuvers, frozenset(self.deferred), frozenset(self.route_deferrals),
            frozenset(self.plan_refusals()), frozenset(blocked_goals), recovery, scan_stamp,
            self.stopped_departure_supported(), tuple(map(tuple, self.footprint.polygon)),
            self.capability, None if self.verified_strategies is None else frozenset(self.verified_strategies),
            self.pose_margin or 0., self.lookahead, self.travel_reference)

    def choose_strategy(self, observation, progress, *, recovery=False, blocked_goals=()):
        snapshot = self.strategy_input(observation, recovery, blocked_goals)
        if snapshot is None:
            self.status("WAITING_FOR_DEPARTURE_OBSERVATION")
            return None
        if self.strategy_process is None:
            result = compute_strategy(snapshot, progress)
        else:
            result = self.strategy_process.poll()
            if result is None:
                if (self.strategy_inflight is None
                        and snapshot.relevant_state() != self.exhausted_strategy):
                    self.strategy_generation += 1
                    snapshot = replace(snapshot, generation=self.strategy_generation)
                    self.strategy_process.submit(snapshot)
                    self.strategy_inflight = snapshot
                return None
            submitted, self.strategy_inflight = self.strategy_inflight, None
            self.report["strategy_evaluation"] = dict(
                generation=result.generation, duration_ns=result.duration_ns,
                pose_stamp_ns=submitted.start.stamp_ns, scan_stamp_ns=submitted.scan_stamp,
                local_stamp_ns=submitted.local.stamp)
            result = self.reconcile_strategy(submitted, snapshot, result)
            if result is None:
                return None
        if result.selected is None:
            self.exhausted_strategy = snapshot.relevant_state()
            self.status("WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE")
            return None
        if self.strategy_process is not None:
            if self.strategy_authority() != snapshot.authority or not self.local_costmap_fresh(snapshot.local):
                return None
            self.report["strategy_evaluation"]["authorized_pose_stamp_ns"] = snapshot.start.stamp_ns
            self.report["strategy_evaluation"]["authorized_costmap_stamp_ns"] = snapshot.local.stamp
            self.report["strategy_evaluation"]["authorized_scan_stamp_ns"] = snapshot.scan_stamp
            self.report["strategy_evaluation"]["authorization_ros_ns"] = self.check.get_clock().now().nanoseconds
        self.selected = result.selected
        self.report["departure_strategy"] = self.selected.kind
        return self.select((self.selected.goal, result.viewpoint), observation, recovery=recovery)

    def reconcile_strategy(self, submitted, current, result):
        if (result.generation != submitted.generation or submitted.continuity != current.continuity
                or submitted.authority != current.authority or submitted.recovery != current.recovery
                or submitted.history != current.history):
            return None
        if result.selected is None:
            return result if submitted.relevant_state() == current.relevant_state() else None
        selected = result.selected
        goal = selected.goal
        if (goal in current.refused_goals or goal[:2] in current.blocked_goals
                or current.grid.cell(*current.grid.index(*goal[:2])) != 0):
            return None
        # The worker result is advisory. Recheck the selected physical exit
        # from current evidence, without republishing old stamps or requiring an
        # unrelated map cell to stay unchanged while the calculation runs.
        route = [current.start.se2, *(transform(submitted.start.se2, point) for point in result.proxy[1:])]
        support = departure_support(current, self.footprint, result.proxy, route=route)
        if support is None or deferred(current, goal, support) or failed_departure(support, current.history):
            return None
        return replace(result, selected=replace(selected, support=support))

    def plan_refusals(self):
        return {fact.goal for fact in self.world.maneuvers
                if fact.outcome == Outcome.PLAN_REFUSED and self.revision.hex() in fact.evidence}

    def record_maneuver(self, row):
        event = row["event"]
        action = row.get("action") or {}
        native = row.get("reason") or row.get("outcome") or event
        code = action.get("error_code", row.get("error_code"))
        outcome = None
        if event == "PLAN_RESULT":
            if row.get("start_stamp_ns") and row.get("start"):
                self.maneuver_start = StampedPose("map", row["start_stamp_ns"], tuple(row["start"]))
            self.plan = tuple(tuple(item["position_m"][:2]) +
                              (planar_yaw(item["orientation_xyzw"]) if "orientation_xyzw" in item else None,)
                              for item in row.get("path", ()))
            self.plan_stamp = row.get("path_stamp_ns")
            if (row.get("status"), code) != (GoalStatus.STATUS_SUCCEEDED, 0):
                outcome = Outcome.PLAN_REFUSED
        elif event == "GOAL_DEFERRED":
            if native == "LOCALIZATION_UNAVAILABLE":
                outcome = Outcome.LOCALIZATION_TEMPORARILY_UNAVAILABLE
            elif native == "NATIVE_DEPARTURE_BLOCKED":
                outcome = Outcome.DEPARTURE_BLOCKED
            elif native in {"APPROACH_REPEATS_NO_VALID_CONTROL", "APPROACH_REPEATS_FAILED_DEPARTURE"} and self.selected is not None:
                self.deferred.add((self.selected.goal, self.selected.support.support_key, self.revision))
        elif event == "FOLLOW_PATH_INTERRUPTED":
            outcome = (Outcome.CRITICAL_ACTUATOR_FAULT if row.get("controller_fault")
                       else Outcome.EXECUTION_INTERRUPTED)
        elif event == "FOLLOW_PATH_RESULT":
            if self.capability == "lattice" and native in {
                    "MANEUVER_ROTATION_PRIMITIVE_UNSUPPORTED", "MANEUVER_DEPARTURE_BLOCKED",
                    "MANEUVER_CONTINUATION_WRONG_DIRECTION", "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", "SPIN_FAILED", "SPIN_REJECTED", "SPIN_UNAVAILABLE"}:
                if self.selected is not None:
                    self.route_deferrals.add((self.selected.goal, self.selected.support.support_key))
                if native == "MANEUVER_DEPARTURE_BLOCKED":
                    code = None
                outcome = (Outcome.ROUTE_UNSUPPORTED if native in {"MANEUVER_ROTATION_PRIMITIVE_UNSUPPORTED", "MANEUVER_CONTINUATION_WRONG_DIRECTION",
                                         "SPIN_REJECTED", "SPIN_UNAVAILABLE"}
                           else Outcome.DEPARTURE_BLOCKED if native == "MANEUVER_DEPARTURE_BLOCKED"
                           else Outcome.INSUFFICIENT_PROGRESS)
            elif native in {"MANEUVER_INITIAL_FOOTPRINT_SUPPORT_UNVERIFIED", "MANEUVER_OBSERVATION_UNAVAILABLE",
                            "NATIVE_DEPARTURE_OBSERVATION_UNAVAILABLE", "APPROACH_REPEATS_FAILED_DEPARTURE"}:
                outcome, code = Outcome.EXECUTION_INTERRUPTED, None
            elif native in {"FOLLOW_PATH_SUCCEEDED", "MANEUVER_ROUTE_COMPLETED_AFTER_STOP"}:
                outcome = Outcome.SUCCEEDED
            elif native == "NATIVE_DEPARTURE_BLOCKED":
                outcome, code = Outcome.DEPARTURE_BLOCKED, None
            elif native == "MOTION_BLOCKED":
                outcome = Outcome.MOTION_BLOCKED_AFTER_TRACTION
            elif code == FollowPath.Result.NO_VALID_CONTROL:
                outcome = (Outcome.CONTROLLER_REFUSAL_PROGRESS_UNKNOWN if row.get("accepted_nonzero_commands") != 0 and row.get("armed_epoch") is not None
                           else Outcome.CONTROLLER_REFUSED_BEFORE_MOTION)
            elif code == FollowPath.Result.FAILED_TO_MAKE_PROGRESS:
                outcome = Outcome.INSUFFICIENT_PROGRESS
            elif native in {"RECOVERY_LOCALIZATION_UNAVAILABLE_BEFORE_ARM", "MANEUVER_LOCALIZATION_UNAVAILABLE"}:
                outcome = Outcome.LOCALIZATION_TEMPORARILY_UNAVAILABLE
            else:
                outcome = Outcome.EXECUTION_INTERRUPTED
        if outcome is None:
            return
        stop = row.get("stop") or {}
        evidence = (event, self.plan_stamp, self.revision.hex())
        if self.native_frontiers and outcome == Outcome.PLAN_REFUSED:
            evidence += (("goal_support", goal_support(self.grid, row["goal"], self.footprint.radius)),)
        departure = row.get("departure_observation")
        if departure:
            evidence += (("departure_observation", departure["stamp_ns"], departure["map_stamp_ns"],
                          departure["local_stamp_ns"], departure["scan_stamp_ns"]),)
        poses = tuple(StampedPose(frame, p["stamp_ns"], (*p["position_m"][:2], planar_yaw(p["orientation_xyzw"])))
                      for frame, p in (row.get("stopped_poses") or {}).items() if "stamp_ns" in p)
        for part in row.get("maneuvers") or ():
            state = part.get("post_stop_controller") or {}
            if (part.get("visited_stop_verified", part.get("completion_verified")) and part.get("priority_stop_verified")
                    and part.get("follow_path_terminated") and state.get("mode") == "STOPPED"
                    and "stopped_odom_pose" in part):
                stamp = part["stopped_stamp_ns"]
                poses += (StampedPose("odom", stamp, tuple(part["stopped_odom_pose"])),
                          StampedPose("map", stamp, tuple(part["stopped_pose"])))
                evidence += (("verified_maneuver_stop", stamp, state["epoch"]),)
        fact = ManeuverOutcome(self.attempt_index, self.capability, outcome, self.maneuver_start,
                               tuple(row.get("goal") or row.get("requested_goal") or self.inflight or ()),
                               self.plan, self.actual_departure, poses,
                               stop.get("boot_session_id") or self.report.get("boot_session_id"),
                               row.get("armed_epoch"), stop.get("epoch"), native, code,
                               evidence,
                               self.selected.kind if self.selected else None,
                               bool(stop), row.get("action_terminated"),
                               row.get("accepted_nonzero_commands"), self.continuity())
        self.world.observe_maneuver(fact)
        if self.journal is not None:
            try:
                self.journal({"event": "SPATIAL_MANEUVER_OUTCOME", **asdict(fact)})
            except (OSError, ValueError, TypeError) as exc:
                self.report["spatial_experience_evidence_error"] = str(exc)

    def save_map(self, directory):
        self.world.observe_map(self.check.live_map)
        if self.world.map_source is None:
            return
        target = directory / "unified_occupancy_grid.json"
        temporary = target.with_suffix(".tmp")
        temporary.write_text(json.dumps(self.world.map_source) + "\n")
        temporary.replace(target)
        self.report["mission_map"] = target.name
