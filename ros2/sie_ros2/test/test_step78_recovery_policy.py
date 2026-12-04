from dataclasses import replace

from sie.contracts.motion_recovery import StoppedMotionBlock
from sie.decision_engine.engine import recovery_goal
from sie.task_evaluator.evaluator import evaluate_recovery
from sie.world_state.updater import WorldStateManager
from tools.diagnostics.step75_6b.recorded_grid import Grid
from test_exploration_mission import grid


def test_recovery_selects_alternative_in_connected_observed_free_space():
    world = WorldStateManager()
    occupancy = Grid(grid(1, "########", "#....??#", "#....??#", "########"))
    block = StoppedMotionBlock("74CA1FAAC551FE84", 41, 41, "BREAKAWAY_NOT_FOUND",
                               "LEFT", 358910, 500, (2.20, .8))
    world.observe_stopped_motion_block(block)
    world.observe_navigation(occupancy, ((.75, .75, 0), 499))
    assert evaluate_recovery(world.navigation, world.stopped_motion_block) is None
    world.observe_navigation(occupancy, ((.75, .75, 0), 500))
    progress = evaluate_recovery(world.navigation, world.stopped_motion_block)
    goal, view = recovery_goal(world.navigation, progress, block, set(),
                               travel_reference=.5, lookahead=.3)
    assert occupancy.cell(*view.cell) == 0
    assert view.cell != occupancy.index(*block.failed_goal_xy)
    assert view.cell != progress.start_cell
    attempted = {occupancy.center(*v.cell) for v in progress.viewpoints}
    assert recovery_goal(world.navigation, progress, block, attempted,
                         travel_reference=.5, lookahead=.3) is None
    unknown_start = replace(world.navigation, pose=(2.75, .75, 0))
    assert evaluate_recovery(unknown_start, block) is None


def test_retreat_requires_a_known_connected_previous_position():
    from sie.task_evaluator.evaluator import recovery_retreat_cell

    world = WorldStateManager()
    occupancy = Grid(grid(1, "########", "#..#..?#", "########"))
    world.observe_navigation(occupancy, ((.75, .75, 0), 500))
    block = StoppedMotionBlock("74CA1FAAC551FE84", 41, 41, "BREAKAWAY_NOT_FOUND",
                               "LEFT", 358910, 500, (.75, .75), (1.25, .75))
    progress = evaluate_recovery(world.navigation, block)
    retreat = recovery_retreat_cell(world.navigation, block)
    assert retreat == (2, 1)
    assert recovery_goal(world.navigation, progress, block, set(),
                         travel_reference=.5, lookahead=.3, retreat_cell=retreat)[0][:2] == (1.25, .75)
    for position in ((2.25, .75), (3.25, .75)):
        assert recovery_retreat_cell(world.navigation, replace(block, prior_start_xy=position)) is None
