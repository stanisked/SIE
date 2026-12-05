"""Single writer for the observed navigation state of an exploration mission."""

from dataclasses import dataclass


@dataclass(frozen=True)
class SpatialObservation:
    grid: object
    pose: tuple
    pose_stamp_ns: int


class WorldStateManager:
    def __init__(self):
        self._observation = None
        self._map_source = None
        self._stopped_motion_block = None
        self._maneuvers = []

    def observe_map(self, source):
        self._map_source = source

    @property
    def map_source(self):
        return self._map_source

    def observe_navigation(self, grid, localization):
        # The spatial input adapter validates the grid, and the navigation
        # binding supplies a fresh pose using the current encoder stamp.
        self._observation = (SpatialObservation(grid, *localization)
                             if grid is not None and localization is not None else None)

    @property
    def navigation(self):
        return self._observation

    def observe_stopped_motion_block(self, observation):
        self._stopped_motion_block = observation

    @property
    def stopped_motion_block(self):
        return self._stopped_motion_block

    def observe_maneuver(self, fact):
        self._maneuvers.append(fact)

    @property
    def maneuvers(self):
        return tuple(self._maneuvers)
