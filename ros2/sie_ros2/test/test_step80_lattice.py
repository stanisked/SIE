import json
import math
from types import SimpleNamespace

import pytest

from tools.diagnostics.step80_lattice import configure


def test_candidate_leaves_baseline_and_goal_checker_unchanged(tmp_path):
    source = tmp_path / "diff.json"
    angles = [0, math.pi / 2, math.pi, 3 * math.pi / 2]
    control_set = {
        "lattice_metadata": {"motion_model": "diff", "grid_resolution": .05,
                             "heading_angles": angles, "turning_radius": .50},
        "primitives": [{"poses": [[0, 0, 0], end]}
                       for end in ([.1, 0, 0], [.5, .5, math.pi / 2], [0, 0, math.pi / 2])],
    }
    source.write_text(json.dumps(control_set))
    planner = {"planner_server": {"ros__parameters": {"GridBased": {"plugin": "NavFn"}}}}
    controller = {"/controller_server": {"ros__parameters": {
        "progress_checker": {"plugin": "nav2_controller::PoseProgressChecker"},
        "FollowPath": {"use_rotate_to_heading": True, "allow_reversing": False,
                       "use_collision_detection": True},
        "goal_checker": {"xy_goal_tolerance": .02},
    }}}
    geometry = SimpleNamespace(track_width_m=.29)
    selected, follower, info = configure(planner, controller, source, .05, geometry)
    assert planner["planner_server"]["ros__parameters"]["GridBased"]["plugin"] == "NavFn"
    new = selected["planner_server"]["ros__parameters"]["GridBased"]
    assert new["allow_reverse_expansion"] and not new["allow_unknown"] and not new["smooth_path"]
    rpp = follower["/controller_server"]["ros__parameters"]
    assert rpp["FollowPath"]["allow_reversing"] and not rpp["FollowPath"]["use_rotate_to_heading"]
    assert rpp["FollowPath"]["use_collision_detection"]
    assert rpp["goal_checker"]["xy_goal_tolerance"] == .02
    assert info["rotation_primitives"] == 1
    with pytest.raises(ValueError, match="GRID_RESOLUTION"):
        configure(planner, controller, source, .1, geometry)
