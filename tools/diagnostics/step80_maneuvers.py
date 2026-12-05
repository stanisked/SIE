"""Shared SE(2) paths and scoring for the isolated maneuver comparison."""

import math


def rotation_segment(x, y, angle, headings):
    return [(x, y, yaw) for yaw in headings if 0 < yaw < angle] + [(x, y, angle)]


def explicit_maneuvers(headings):
    """Preserve intentional cusps and in-place turns in the actual ROS Path."""
    pivot = rotation_segment(0., 0., math.pi / 2, headings)
    corner = rotation_segment(.45, 0., math.pi / 2, headings)
    return {
        "cusp": [(0., 0., 0.), (.15, 0., 0.), (.30, 0., 0.), (.45, 0., 0.),
                 (.30, 0., 0.), (.15, 0., 0.), (0., 0., 0.), (-.15, 0., 0.)],
        "pure_rotation": [(0., 0., 0.), *pivot],
        "embedded_rotation": [(0., 0., 0.), (.15, 0., 0.), (.30, 0., 0.),
                              (.45, 0., 0.), *corner,
                              (.45, .15, math.pi / 2), (.45, .30, math.pi / 2),
                              (.45, .45, math.pi / 2)],
    }


def path_intent(poses):
    """Ordered nonzero motions, inferred from the source SE(2) poses."""
    motion = []
    for a, b in zip(poses, poses[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        if math.hypot(dx, dy) < 1e-8:
            if abs(math.remainder(b[2] - a[2], math.tau)) < 1e-8:
                continue
            kind = "ROTATION"
        else:
            kind = "FORWARD" if dx * math.cos(a[2]) + dy * math.sin(a[2]) >= 0 else "REVERSE"
        if not motion or motion[-1] != kind:
            motion.append(kind)
    return motion


def wheel_sign_changes(pairs):
    return [sum(a != b for a, b in zip(signs, signs[1:]))
            for wheel in zip(*pairs)
            for signs in [[math.copysign(1., value) for value in wheel if value]]]
