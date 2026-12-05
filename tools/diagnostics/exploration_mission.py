"""Autonomous R38 command provider for the existing Nav2 supervisor."""

from hashlib import sha256
from dataclasses import asdict, replace
import json
import math
import time

from action_msgs.msg import GoalStatus

from sie.contracts.maneuver import ManeuverOutcome, Outcome, StampedPose
from sie.contracts.motion_recovery import StoppedMotionBlock
from sie.decision_engine.engine import departure_strategy
from sie.decision_engine.engine import approach_signature, arrival_heading, exploration_goal, recovery_goal
from sie.task_evaluator.evaluator import (
    DepartureValue, evaluate_departures, failed_departure,
    evaluate_exploration, evaluate_recovery, observed_return_cell, recovery_retreat_cell,
)
from nav2_msgs.action import FollowPath

from .step75_6d.local_costmap import TOPIC as LOCAL_COSTMAP
from sie.world_state.updater import WorldStateManager

from .step75_6b.recorded_grid import Grid, planar_yaw
from .step80_experience import (cost_grid, departure_context, departure_model, pose_of, prefix, probe,
                                relative, spatial_departure, swept_region, transform)
from rclpy.time import Time
from tf2_ros import TransformException
from .step77_4_motion import LineCommands, MissionComplete, localization


class ExplorationMission:
    def __init__(self, check, report, *, commands=None, locate=localization, travel_reference=.5,
                 lookahead=.3, approach_distance=.15, journal=None, footprint=None, capability="navfn",
                 verified_strategies=None, pose_margin=None):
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
                self.attempted.clear()
                self.failed.clear()
                self.retry_after_stamp = None
                self.last_successful_start = None
                self.deferred.clear()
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

    def continuity(self):
        return f'{self.report.get("boot_session_id")}:{self.report.get("odometry_continuity_epoch", 0)}'

    def strategic_observation(self, observed):
        raw = getattr(self.check, "grids", {}).get(LOCAL_COSTMAP)
        if (observed is None or raw is None or raw["frame"] != "odom"
                or not self.report.get("boot_session_id")):
            return None
        try:
            row = self.check.tf_buffer.lookup_transform(
                "odom", "base_link", Time(nanoseconds=observed.stamp_ns))
            vector, q = row.transform.translation, row.transform.rotation
            pose = (vector.x, vector.y, planar_yaw((q.x, q.y, q.z, q.w)))
            return cost_grid(raw), StampedPose("odom", observed.stamp_ns, pose)
        except (TransformException, ValueError):
            return None

    def global_support(self, route):
        return tuple(sorted((tuple(round(value, 6) for value in self.grid.center(*cell)), self.grid.cell(*cell))
                            for cell in swept_region(self.grid, route, self.footprint)))

    def current_obstacle_stamp(self, local):
        from .step75_6e.controller import COSTMAP_MAX_AGE_S, INPUT_MAX_AGE_S, input_is_fresh

        now = self.check.get_clock().now().nanoseconds
        monotonic = time.monotonic_ns()
        receipt = self.check.grid_receipt_s.get(LOCAL_COSTMAP)
        if receipt is None or not input_is_fresh(receipt, local.stamp, monotonic / 1e9, now, COSTMAP_MAX_AGE_S):
            return None
        for stamp, scan in reversed(self.check.scans.items()):
            if now - stamp > INPUT_MAX_AGE_S * 1e9:
                break
            arrival = scan["receipt_monotonic_ns"]
            if (stamp <= min(now, local.stamp) and scan["input_tf"] == "AVAILABLE"
                    and 0 <= monotonic - arrival <= INPUT_MAX_AGE_S * 1e9
                    and arrival / 1e9 <= receipt):
                return stamp
        return None

    def stopped_departure_supported(self):
        owner = getattr(self.check, "uart_worker", None)
        return (self.pose_margin is not None and owner is not None and owner.mode in {"LEGACY", "STOPPED"}
                and not owner.armed and not owner.transition and owner.quiet_feedback())

    def evaluate_departure(self, grid, local, start, anchor, route, scan_stamp, *,
                           initial_unknown=None, initial_origin=None):
        odom = [transform(anchor.se2, relative(start.se2, point)) for point in route]
        return spatial_departure(self.footprint, grid, local, route, odom,
                                 margin=self.pose_margin or 0.,
                                 initial_unknown=initial_unknown if scan_stamp is not None else None,
                                 initial_origin=initial_origin)

    def maneuver_departure(self, part, expected, stopped_stamp, tolerances):
        from .step75_6e.controller import COSTMAP_MAX_AGE_S
        from .step81_route import rotation_target

        # A previous goal's departure record cannot describe a refusal before
        # this invocation assembled its observation.
        self.report["maneuver_departure"] = None
        localized = self.locate(self.check)
        if localized is None:
            self.rotation_exit = None
            return "MANEUVER_LOCALIZATION_UNAVAILABLE"
        stamped = StampedPose("map", localized[1], localized[0])
        if expected is not None and (math.dist(stamped.se2[:2], expected[:2]) > tolerances[0]
                or abs(math.remainder(stamped.se2[2] - expected[2], math.tau)) > tolerances[1]):
            return "MANEUVER_LOCALIZATION_CHANGED"
        current = self.strategic_observation(stamped)
        if current is None:
            self.rotation_exit = None
            return "MANEUVER_OBSERVATION_UNAVAILABLE"
        local, anchor = current
        now = self.check.get_clock().now().nanoseconds
        if (not 0 <= now - local.stamp <= COSTMAP_MAX_AGE_S * 1e9
                or stopped_stamp is not None and local.stamp <= stopped_stamp):
            self.rotation_exit = None
            return "MANEUVER_OBSERVATION_UNAVAILABLE"
        if self.check.live_map is None:
            return "MANEUVER_OBSERVATION_UNAVAILABLE"
        live = Grid(self.check.live_map)
        live.require_axis_aligned_costmap()
        points = [pose_of(p.pose) for p in part.path.poses]
        rotating = part.direction == "ROTATION"
        scan_stamp = self.current_obstacle_stamp(local) if rotating or self.pose_margin is not None else None
        if rotating and scan_stamp is None:
            self.rotation_exit = None
            return "MANEUVER_OBSERVATION_UNAVAILABLE"
        initial = self.stopped_departure_supported()
        origin = None
        if rotating:
            frame = (live.origin, live.orientation, live.resolution, self.continuity())
            if expected is not None:
                self.rotation_exit = None
            else:
                initial = None
                if self.rotation_exit is not None:
                    old_frame, origin_map, origin_odom, old_map, old_odom, remaining, origin = self.rotation_exit
                    # A map correction can change which global cells belong to
                    # the original body. Keep the exception only if continuous
                    # odometry and the current map pose still agree.
                    projected = transform(origin_map.se2, relative(origin_odom.se2, anchor.se2))
                    correction = (math.dist(projected[:2], stamped.se2[:2]) + self.footprint.radius
                                  * abs(math.remainder(projected[2] - stamped.se2[2], math.tau)))
                    if frame == old_frame and correction <= (self.pose_margin or 0.):
                        progress = self.evaluate_departure(live, local, old_map, old_odom,
                                                           (old_map.se2, stamped.se2), scan_stamp,
                                                           initial_unknown=remaining, initial_origin=origin)
                        if progress["global"] is None and progress["local"] is None:
                            initial = progress["remaining"]
            route = (stamped.se2, rotation_target(stamped.se2, part))
        else:
            self.rotation_exit = None
            route = prefix([stamped.se2, *points], self.lookahead, self.footprint.radius)

        verdict = self.evaluate_departure(live, local, stamped, anchor, route, scan_stamp,
                                          initial_unknown=initial, initial_origin=origin)
        hits = {key: verdict[key] for key in ("global", "local")}
        if rotating and not any(hits.values()):
            # Only actual movement may retire an eligible cell. Do not retire
            # cells merely because a future portion of the requested Spin exits.
            origin = frozenset(verdict["initial_unknown"])
            remaining = origin if initial is True else initial or frozenset()
            origin_map, origin_odom = self.rotation_exit[1:3] if self.rotation_exit else (stamped, anchor)
            self.rotation_exit = (frame, origin_map, origin_odom, stamped, anchor, remaining, origin)
        self.report["maneuver_departure"] = dict(
            stamp_ns=stamped.stamp_ns, map_pose=stamped.se2, odom_pose=anchor.se2,
            map_stamp_ns=live.stamp, local_stamp_ns=local.stamp, scan_stamp_ns=scan_stamp,
            footprint_margin_m=self.pose_margin, initial_unknown=verdict.get("initial_unknown", []), hits=hits)
        local_hit = hits["local"] or {}
        if ((hits["global"] and hits["global"]["reason"] == "INITIAL_FOOTPRINT_SUPPORT")
                or local_hit.get("reason") == "INITIAL_FOOTPRINT_SUPPORT"):
            if scan_stamp is None and self.pose_margin is not None:
                return "MANEUVER_OBSERVATION_UNAVAILABLE"
            return "MANEUVER_INITIAL_FOOTPRINT_SUPPORT_UNVERIFIED"
        return "MANEUVER_DEPARTURE_BLOCKED" if any(hits.values()) else None

    def choose_strategy(self, observation, progress, *, recovery=False, blocked_goals=()):
        start = StampedPose("map", observation.pose_stamp_ns, observation.pose)
        current = self.strategic_observation(start)
        if current is None:
            self.status("WAITING_FOR_DEPARTURE_OBSERVATION")
            return None
        local, anchor = current
        proposals = []
        continuity = self.continuity()
        available = {view.cell: view for view in progress.viewpoints}
        scan_stamp = self.current_obstacle_stamp(local) if self.pose_margin is not None else None
        initial_unknown = self.stopped_departure_supported()
        refused_goals = self.plan_refusals()
        visited = [p for fact in self.world.maneuvers if fact.outcome == Outcome.SUCCEEDED and fact.continuity == continuity
                   for p in fact.stopped if p.frame == "odom"]

        def option(kind, pose, proxy, usefulness, reverse=False):
            if self.verified_strategies is not None and kind not in self.verified_strategies:
                return
            odom_route = [transform(anchor.se2, point) for point in proxy]
            support = departure_context(local, anchor, odom_route, self.footprint, continuity)
            if pose in refused_goals or pose[:2] in blocked_goals:
                return
            route = [transform(start.se2, point) for point in proxy]
            if self.capability == "lattice":
                support = replace(support, global_support=self.global_support(route))
                if (pose, support.support_key) in self.route_deferrals:
                    return
            verdict = self.evaluate_departure(observation.grid, local, start, anchor, route, scan_stamp,
                                              initial_unknown=initial_unknown)
            if verdict["global"] is not None or verdict["local"] is not None:
                return
            # A planner refusal is goal-specific. An unchanged map publication
            # timestamp alone cannot revive it. Controller refusals use local support.
            if (pose, support.support_key, self.revision) in self.deferred:
                return
            yaw = proxy[-1][2]
            arrival = transform(anchor.se2, relative(start.se2, pose))
            revisits = any(math.dist(arrival[:2], p.se2[:2]) < local.resolution for p in visited)
            # Return is deliberately a revisit. Frontier/departure scoring
            # discounts repeated observations at a previously reached position.
            if revisits and kind != "RETURN":
                usefulness /= 2
            proposals.append(DepartureValue(kind, pose, support, usefulness, abs(yaw), reverse))

        # Expensive swept models operate on distinct grid-scale departure
        # directions. Remote viewpoints behind the same exit compete by
        # expected usefulness before the occupied support is sampled.
        exits = {}
        for view in progress.viewpoints:
            if view.cell == progress.start_cell:
                continue
            x, y = observation.grid.center(*view.cell)
            dx, dy = x - start.se2[0], y - start.se2[1]
            yaw = math.atan2(dy, dx)
            d = math.hypot(dx, dy)
            end = min(self.lookahead, d)
            angle = math.remainder(yaw - start.se2[2], math.tau)
            key = tuple(round(v / observation.grid.resolution) for v in
                        (end * math.cos(angle), end * math.sin(angle)))
            value = (math.sqrt(view.information_cells) * view.clearance /
                     ((1 + view.frontier_distance) * (1 + d / self.travel_reference)))
            if d < observation.grid.resolution:
                continue
            goal = (x, y, yaw)
            if goal not in refused_goals and (key not in exits or value > exits[key][0]):
                exits[key] = value, goal, angle, end
        for value, goal, angle, length in exits.values():
            proxy = ((0., 0., 0.), (0., 0., angle),
                     (length * math.cos(angle), length * math.sin(angle), angle))
            option("FRONTIER_DEPARTURE", goal, proxy, value)

        for kind, angle, reverse in (("FORWARD", 0., False), ("ARC_LEFT", math.pi / 4, False),
                                      ("ARC_RIGHT", -math.pi / 4, False), ("REVERSE", 0., True),
                                      ("ROTATE_LEFT_AND_DEPART", math.pi / 2, False),
                                      ("ROTATE_RIGHT_AND_DEPART", -math.pi / 2, False)):
            # XY planning cannot promise reverse or rotation primitives.
            if self.capability == "navfn" and reverse:
                continue
            if kind.startswith("ROTATE"):
                proxy = ((0., 0., 0.), (0., 0., angle),
                         (self.lookahead * math.cos(angle), self.lookahead * math.sin(angle), angle))
            else:
                proxy = probe(self.lookahead, angle, reverse)
            goal = transform(start.se2, proxy[-1])
            view = available.get(observation.grid.index(*goal[:2]))
            if view is not None:
                option(kind, goal, proxy, math.sqrt(view.information_cells) / (1 + view.frontier_distance),
                       reverse)

        for fact in self.world.maneuvers:
            if fact.outcome != Outcome.SUCCEEDED or fact.continuity != continuity:
                continue
            stopped = next((p for p in fact.stopped if p.frame == "odom"), None)
            if stopped is None:
                continue
            offset = relative(anchor.se2, stopped.se2)
            length = math.hypot(*offset[:2])
            if length < observation.grid.resolution:
                continue
            # This is a new projection of the retained waypoint from continuous
            # odometry. Its present usefulness depends on current map support.
            yaw = math.atan2(offset[1], offset[0])
            next_pose = (offset[0], offset[1], yaw)
            route = prefix(((0., 0., 0.), (0., 0., yaw), next_pose),
                           self.lookahead, self.footprint.radius)
            goal = transform(start.se2, next_pose)
            if observed_return_cell(observation, goal[:2]) is not None:
                option("RETURN", goal, route, min(1., length / self.lookahead))

        selected = departure_strategy(evaluate_departures(proposals, self.world.maneuvers))
        if selected is None:
            self.status("WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE")
            return None
        self.selected = selected
        self.report["departure_strategy"] = selected.kind
        return self.select((selected.goal, available.get(observation.grid.index(*selected.goal[:2]))),
                           observation, recovery=recovery)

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
            elif native in {"MANEUVER_INITIAL_FOOTPRINT_SUPPORT_UNVERIFIED", "MANEUVER_OBSERVATION_UNAVAILABLE"}:
                outcome, code = Outcome.EXECUTION_INTERRUPTED, None
            elif native == "FOLLOW_PATH_SUCCEEDED":
                outcome = Outcome.SUCCEEDED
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
        departure = row.get("departure_observation")
        if departure:
            evidence += (("departure_observation", departure["stamp_ns"], departure["map_stamp_ns"],
                          departure["local_stamp_ns"], departure["scan_stamp_ns"]),)
        poses = tuple(StampedPose(frame, p["stamp_ns"], (*p["position_m"][:2], planar_yaw(p["orientation_xyzw"])))
                      for frame, p in (row.get("stopped_poses") or {}).items() if "stamp_ns" in p)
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
