"""Conservative sweep of a car's physical envelope past surveyed solid buildings."""

from collections import defaultdict
from functools import lru_cache
import math

from vehicle_dynamics import DEFAULT_SPEC
from vehicle_path import LanePath, WORLD_PER_METRE


def _bounds(points):
    xs, ys = zip(*points)
    return min(xs), min(ys), max(xs), max(ys)


def _cells(bounds):
    x1, y1, x2, y2 = (math.floor(a / 20) for a in bounds)
    for x in range(x1, x2 + 1):
        for y in range(y1, y2 + 1):
            yield x, y


def _touches(center_x, center_y, c, s, half_length, half_width, poly):
    """Transform the polygon to the body frame; slab-clip its edges to the box."""
    pts = [
        (
            (x - center_x) * c + (y - center_y) * s,
            -(x - center_x) * s + (y - center_y) * c,
        )
        for x, y in poly
    ]
    contains_center = False
    prev_x, prev_y = pts[-1]
    for x, y in pts:
        if (prev_y > 0) != (y > 0) and prev_x - prev_y * (x - prev_x) / (
            y - prev_y
        ) > 0:
            contains_center = not contains_center
        if (
            min(prev_x, x) <= half_length
            and max(prev_x, x) >= -half_length
            and min(prev_y, y) <= half_width
            and max(prev_y, y) >= -half_width
        ):
            t_min, t_max = 0.0, 1.0
            for a, b, h in ((prev_x, x, half_length), (prev_y, y, half_width)):
                if abs(b - a) > 1.0e-12:
                    t0, t1 = sorted(((-h - a) / (b - a), (h - a) / (b - a)))
                    t_min = max(t_min, t0)
                    t_max = min(t_max, t1)
            if t_min <= t_max:
                return True
        prev_x, prev_y = x, y
    return contains_center


class BuildingClearance:
    def __init__(self, nodes, buildings):
        self.nodes = nodes
        self.grid = defaultdict(list)
        for building in buildings:
            if (
                building["kind"] == "roof"
            ):  # elevated open canopies, rather than enclosed volumes
                continue
            polygon = tuple(
                (x / WORLD_PER_METRE, z / WORLD_PER_METRE)
                for x, z in building["points"]
            )
            box = _bounds(polygon)
            record = (box, polygon)
            for cell in _cells(box):
                self.grid[cell].append(record)

    @lru_cache(maxsize=768)
    def clear_route(self, route):
        try:
            lane = LanePath([self.nodes[n] for n in route])
        except ValueError:
            return False
        length = DEFAULT_SPEC.length * 0.5
        width = DEFAULT_SPEC.width * 0.5
        offset = length - DEFAULT_SPEC.rear_overhang
        count = max(1, math.ceil(lane.length / 0.6))
        interval = lane.length / count
        lever = math.hypot(DEFAULT_SPEC.nose, width)
        for i in range(count + 1):
            at = interval * i
            pose = lane.pose(at)
            c, s = math.cos(pose.heading), math.sin(pose.heading)
            x, y = pose.x + c * offset, pose.y + s * offset
            # A body point travels at most (1 + |k| * lever) times the axle arc.
            # This padding contains every intervening pose up to the nearest sample,
            # including on the spiral joining two curvatures.
            curve = lane.curvature_limit(at - 0.5 * interval, at + 0.5 * interval)
            margin = 0.5 * interval * (1 + curve * lever)
            hl, hw = length + margin, width + margin
            hx, hy = hl * abs(c) + hw * abs(s), hl * abs(s) + hw * abs(c)
            bb = (x - hx, y - hy, x + hx, y + hy)
            for cell in _cells(bb):
                for (x1, y1, x2, y2), poly in self.grid.get(cell, ()):
                    if bb[2] < x1 or bb[0] > x2 or bb[3] < y1 or bb[1] > y2:
                        continue
                    if _touches(x, y, c, s, hl, hw, poly):
                        return False
        return True
