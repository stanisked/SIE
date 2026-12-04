"""LD19 SDK 3.0.3 full-revolution geometry for the SLAM-only topic."""

import math

TOPIC = "/sie/lidar/scan_slam"
BEAM_COUNT = 501
ANGLE_INCREMENT = math.tau / (BEAM_COUNT - 1)
TF_QUEUE_SIZE = 3  # Covers two further ~97 ms arrivals during the existing 200 ms TF wait.


def normalize_ld19(source):
    """Project actual driver bins to the nearest fixed angular bin.

    Return ranges and matching intensities. Empty bins remain NaN. At most
    one destination uses an input return, and collisions retain the closest
    measured obstacle. The driver already quantized the original angles.
    """
    count = len(source.ranges)
    if (count < 2 or not math.isclose(source.angle_min, 0, abs_tol=1e-6)
            or not math.isclose(source.angle_max, math.tau, abs_tol=1e-6)
            or not math.isclose(source.angle_increment * (count - 1), math.tau, abs_tol=1e-6)
            or len(source.intensities) not in (0, count)):
        raise ValueError("UNSUPPORTED_LD19_SCAN_GEOMETRY")

    if not (math.isfinite(source.range_max) and 0 <= source.range_min < source.range_max):
        raise ValueError("INVALID_LD19_RANGE_LIMITS")

    ranges = [math.nan] * BEAM_COUNT
    intensities = [math.nan] * BEAM_COUNT if source.intensities else []
    for index, distance in enumerate(source.ranges):
        if not source.range_min < distance < source.range_max:
            continue
        angle = source.angle_min + index * source.angle_increment
        slot = math.floor(angle / ANGLE_INCREMENT + 0.5)
        if math.isnan(ranges[slot]) or distance < ranges[slot]:
            ranges[slot] = distance
            if intensities:
                intensities[slot] = source.intensities[index]
    return ranges, intensities


def slam_scan(source):
    """Keep the original stamp and frame. Rebinning conveys no per-ray times."""
    ranges, intensities = normalize_ld19(source)
    return type(source)(
        header=source.header, angle_min=0.0, angle_max=math.tau,
        angle_increment=ANGLE_INCREMENT, range_min=source.range_min, range_max=source.range_max,
        scan_time=source.scan_time, time_increment=0.0, ranges=ranges, intensities=intensities,
    )
