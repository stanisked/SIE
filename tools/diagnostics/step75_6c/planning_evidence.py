"""Pure evidence checks for the Step 75.6c stationary planning diagnostic."""
import math

NS = 1_000_000_000
POSE_AGE_NS = NS


def fresh(now, stamp, max_age):
    return 0 < stamp <= now and now - stamp <= max_age


def localization_support(when, wheel, mapper):
    """Return the native mapper stamps bracketing the exact wheel sample."""
    if when not in wheel:
        return None
    before = max((stamp for stamp in mapper if stamp <= when), default=0)
    after = min((stamp for stamp in mapper if stamp >= when), default=0)
    if before and after and when - before <= POSE_AGE_NS and after - when <= POSE_AGE_NS:
        return [before, after]
    return None


def stationary_goals(grid, footprint, start):
    """Probe straight corridors from the observed pose, preserving its yaw."""
    if footprint.blocked(grid, start):
        return []
    x, y, yaw = start
    step = grid.resolution
    options = []
    for index in range(16):
        angle = yaw + index * math.tau / 16
        last = start
        for cell in range(1, math.floor(2.0 / step) + 1):
            distance = cell * step
            point = (x + distance * math.cos(angle), y + distance * math.sin(angle), yaw)
            if footprint.sweep(grid, [last, point]):
                break
            last = point
        distance = math.dist(last[:2], start[:2])
        if distance >= 0.25:
            options.append((distance, last))
    return [goal for _, goal in sorted(options, reverse=True)[:6]]


def pose_change(before, after, resolution):
    return (math.dist(before[:2], after[:2]) > resolution / 2
            or abs(math.remainder(after[2] - before[2], math.tau)) > math.radians(2))
