"""Rest-to-rest motion model. Distances are in metres, angles in radians."""
import math
from itertools import pairwise

from planner.common import MIN_ROBOT_SEPARATION

SPEED = 1.0
ACCEL = 0.6
YAW_RATE = 1.0
YAW_ACCEL = 2.0
TRACKING_LIMIT = 0.10
POSITION_TOLERANCE = 0.05
CLEARANCE = MIN_ROBOT_SEPARATION + 2 * TRACKING_LIMIT


def duration(distance, speed, acceleration):
    if distance <= speed**2 / acceleration:
        return 2 * math.sqrt(distance / acceleration)
    return distance / speed + speed / acceleration


def motion_times(points, yaw):
    for a, b in pairwise(points):
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        angle = abs(math.remainder(heading - yaw, math.tau))
        yield duration(angle, YAW_RATE, YAW_ACCEL), duration(math.dist(a, b), SPEED, ACCEL)
        yaw = heading


def drive_elapsed(length, fraction):
    """Time to reach a fraction of a rest-to-rest drive, without stopping there."""
    peak = min(SPEED, math.sqrt(ACCEL * length))
    ramp_distance = peak**2 / (2 * ACCEL)
    distance = length * fraction
    if distance <= ramp_distance:
        return math.sqrt(2 * distance / ACCEL)
    if length - distance <= ramp_distance:
        return duration(length, SPEED, ACCEL) - math.sqrt(2 * (length - distance) / ACCEL)
    return distance / peak + peak / (2 * ACCEL)
