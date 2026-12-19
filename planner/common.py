"""Shared warehouse coordinates and plan loading."""

import json
import math
from dataclasses import dataclass
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parents[1]
CONFIG_FILE = PROJECT_DIR / "config" / "map_config.json"
PATHS_FILE = PROJECT_DIR / "plans" / "mapf_paths.json"

MIN_ROBOT_SEPARATION = 1.5


@dataclass(frozen=True)
class Grid:
    rows: int
    cols: int
    cell_size: float

    def to_world(self, row, col):
        """Use the centre of cell (1, 1) as the Gazebo world origin."""
        return (
            (col - 1) * self.cell_size,
            (1 - row) * self.cell_size,
        )


def load_config():
    return json.loads(CONFIG_FILE.read_text())


def spawn_pose(grid, robot):
    """Return the centre of the planned start cell and the initial yaw in radians."""
    x, y = grid.to_world(*robot["start"])
    yaw = robot.get("spawn_yaw")
    if yaw is None:
        # Older configurations stored the heading as the third spawn value.
        yaw = robot["spawn"][2] if "spawn" in robot else 0.0
    return x, y, float(yaw)


def point_segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if not length_squared:
        return math.dist(point, start)
    dot = (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
    fraction = max(0.0, min(1.0, dot / length_squared))
    return math.dist(point, (start[0] + fraction * dx, start[1] + fraction * dy))


def segment_distance(a, b, c, d):
    """Minimum distance between two finite segments, including diagonal moves and waits."""
    ux, uy = b[0] - a[0], b[1] - a[1]
    vx, vy = d[0] - c[0], d[1] - c[1]
    determinant = ux * vy - uy * vx
    if determinant:
        dx, dy = c[0] - a[0], c[1] - a[1]
        t = (dx * vy - dy * vx) / determinant
        s = (dx * uy - dy * ux) / determinant
        if 0 <= t <= 1 and 0 <= s <= 1:
            return 0.0
    return min(
        point_segment_distance(a, c, d),
        point_segment_distance(b, c, d),
        point_segment_distance(c, a, b),
        point_segment_distance(d, a, b),
    )


def load_plan(config):
    from planner.validation import validate

    plan = json.loads(PATHS_FILE.read_text())
    validate(config, plan)
    return plan
