"""Road-relative, 2-D traffic simulation. Distances are pixels, time is seconds.

The road chart maps (s, d) to (road.center(s) + d, s). All footprints use this
same chart. The controller sees the continuous road and the exact rectangles
of stationary obstacles once their leading edges are within LOOKAHEAD.
"""

from bisect import bisect_right
from dataclasses import dataclass, field
import math
import random

ROAD_HALF = 100
CAR_HALF_W = 10
CAR_HALF_L = 17
CLEARANCE = 5
CRUISE_SPEED = 120
LATERAL_SPEED = 64
BRAKE_ACCEL = 160
LOOKAHEAD = 400
SCENARIOS = ("mixed", "pass", "blocked", "random", "clear")
EDGE = ROAD_HALF - CAR_HALF_W - CLEARANCE
ANCHOR_SPACING = 320
EPS = 1e-9


@dataclass(frozen=True)
class Obstacle:
    s0: float
    s1: float
    left: float
    right: float
    source: str = "fixed"

    def __post_init__(self):
        values = (self.s0, self.s1, self.left, self.right)
        if not all(math.isfinite(v) for v in values) or not (
            self.s0 < self.s1 and -ROAD_HALF <= self.left < self.right <= ROAD_HALF
        ):
            raise ValueError("Obstacle must have finite, ordered bounds on the road")


@dataclass(frozen=True)
class Road:
    seed: int
    length: float
    obstacles: tuple
    _centers: tuple = field(init=False, repr=False)

    def __post_init__(self):
        if not math.isfinite(self.length) or self.length <= 0:
            raise ValueError("Road length must be positive")
        ordered = tuple(sorted(self.obstacles, key=lambda o: o.s0))
        if any(o.s0 < 0 or o.s1 > self.length for o in ordered):
            raise ValueError("Obstacle outside course length")
        rng = random.Random(f"curves:{self.seed}")
        count = math.ceil(self.length / ANCHOR_SPACING)
        anchors = (0,) + tuple(rng.randint(-104, 104) for _ in range(count))
        object.__setattr__(self, "_centers", anchors)
        object.__setattr__(self, "obstacles", ordered)

    def center(self, s):
        position = min(max(s, 0), self.length) / ANCHOR_SPACING
        i = min(int(position), len(self._centers) - 2)
        t = position - i
        smooth = t * t * (3 - 2 * t)
        return self._centers[i] + (self._centers[i + 1] - self._centers[i]) * smooth


def make_road(seed, scenario="mixed"):
    if scenario not in SCENARIOS:
        raise ValueError(f"Unknown scenario: {scenario}")
    length = 2240
    rng = random.Random(f"obstacles:{seed}")
    obstacles = []
    if scenario in ("pass", "blocked", "mixed"):
        obstacles.append(Obstacle(270, 315, -100, 14))
    if scenario == "pass":
        obstacles.extend((Obstacle(660, 714, -22, 100),
                          Obstacle(1160, 1230, -100, -32),
                          Obstacle(1160, 1230, 28, 100)))
    if scenario in ("mixed", "random"):
        stations = (600, 930, 1260, 1590) if scenario == "mixed" else (275, 605, 935, 1265, 1595, 1925)
        for station in stations:
            s0 = station + rng.randint(-22, 22)
            s1 = s0 + rng.randint(32, 60)
            kind = rng.choice(("left", "right", "center", "gap"))
            reach = rng.randint(5, 26)
            if scenario == "random" and rng.random() < 0.12:
                spans = [(-100, 100)]
            elif kind == "left":
                spans = [(-100, reach)]
            elif kind == "right":
                spans = [(-reach, 100)]
            elif kind == "center":
                spans = [(-reach, reach)]
            else:
                middle = rng.randint(-14, 14)
                half_gap = rng.randint(20, 35)
                spans = [(-100, middle - half_gap), (middle + half_gap, 100)]
            obstacles.extend(Obstacle(s0, s1, l, r, "random") for l, r in spans)
        if scenario == "mixed" and rng.randrange(3) == 0:
            # Each station leaves a clear stretch before the next group.
            wall_start = rng.choice(stations) + rng.randint(150, 200)
            obstacles.append(Obstacle(wall_start, wall_start + 45, -ROAD_HALF, ROAD_HALF, "random"))
    if scenario == "blocked":
        obstacles.append(Obstacle(760, 805, -ROAD_HALF, ROAD_HALF))
    return Road(seed, length, tuple(obstacles))


def _free_bands(active):
    """Legal intervals for the car center, including both safety margins."""
    margin = CAR_HALF_W + CLEARANCE
    bands = [(-EDGE, EDGE)]
    for o in active:
        lo, hi = o.left - margin, o.right + margin
        cut = []
        for a, b in bands:
            if b <= lo or a >= hi:
                cut.append((a, b))
            else:
                if a <= lo:
                    cut.append((a, lo))
                if hi <= b:
                    cut.append((hi, b))
        bands = cut
    return bands


def _merge(intervals):
    merged = []
    for lo, hi in sorted(intervals):
        if merged and lo <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(merged[-1][1], hi))
        else:
            merged.append((lo, hi))
    return merged


def _plan(start_s, start_d, length, seen):
    """Propagate reachable lateral intervals to each inflated obstacle face.

    Between two successive faces the free bands are constant. A straight path
    within one of them is safe for its full length. Backtracking from the last
    reachable face then gives a continuous path, including a safe stop point
    when the next slab cannot be entered.
    """
    margin = CAR_HALF_L + CLEARANCE
    faces = {start_s, length}
    for o in seen:
        faces.update(s for s in (o.s0 - margin, o.s1 + margin) if start_s < s < length)
    faces = sorted(faces)
    reachable = [(start_d, start_d)]
    history = []
    for s0, s1 in zip(faces, faces[1:]):
        mid = (s0 + s1) / 2
        bands = _free_bands(o for o in seen if o.s0 - margin < mid < o.s1 + margin)
        travel = (s1 - s0) * LATERAL_SPEED / CRUISE_SPEED
        ends = []
        for a, b in bands:
            for old_lo, old_hi in reachable:
                lo, hi = max(a, old_lo), min(b, old_hi)
                # At a sighting, interpolation can move an exact-fit endpoint
                # by a few ulps. Preserve the reachable tangent in that case.
                if lo <= hi + EPS:
                    if lo > hi:
                        lo = hi = min(max((lo + hi) / 2, a), b)
                    ends.append((max(a, lo - travel), min(b, hi + travel)))
        if not ends:
            break
        history.append((s0, s1, travel, bands, reachable))
        reachable = _merge(ends)

    end = history[-1][1] if history else start_s
    d = min((min(max(0, a), b) for a, b in reachable), key=abs)
    path = [(end, d)]
    for s0, _, travel, bands, origins in reversed(history):
        choices = []
        for a, b in bands:
            if not a - EPS <= d <= b + EPS:
                continue
            for lo, hi in origins:
                left = max(a, lo, d - travel)
                right = min(b, hi, d + travel)
                if left <= right + EPS:
                    choices.append(min(max(0, left), right))
        d = min(choices, key=abs)
        path.append((s0, d))
    return tuple(reversed(path))


class Simulation:
    def __init__(self, road):
        if any(o.s0 < CAR_HALF_L + CLEARANCE
               and o.left - CAR_HALF_W - CLEARANCE < 0 < o.right + CAR_HALF_W + CLEARANCE
               for o in road.obstacles):
            raise ValueError("An obstacle overlaps the car's starting clearance")
        self.road = road
        self.s = self.d = 0.0
        self.speed = float(CRUISE_SPEED)
        self.status = "driving"
        self.path = ()
        self.stop_s = None
        self._seen_count = 0
        self._sense_and_plan()
        remaining = self.path[-1][0] - self.s
        self.speed = min(self.speed, math.sqrt(2 * BRAKE_ACCEL * remaining))
        self._set_status()

    @property
    def seen_obstacles(self):
        return self.road.obstacles[:self._seen_count]

    @property
    def passed(self):
        return sum(o.s1 + CAR_HALF_L <= self.s for o in self.seen_obstacles)

    def _sense_and_plan(self):
        obstacles = self.road.obstacles
        while self._seen_count < len(obstacles) and obstacles[self._seen_count].s0 <= self.s + LOOKAHEAD + EPS:
            self._seen_count += 1
        plan = _plan(self.s, self.d, self.road.length, self.seen_obstacles)
        brake_end = self.s + self.speed ** 2 / (2 * BRAKE_ACCEL)
        if self.path and plan[-1][0] + EPS < brake_end:
            # A newly seen obstacle is 378 px ahead of the inflated front;
            # the old path is still clear for the full braking distance (<=45).
            # Keep that certified prefix if rounding loses a reachable tangent.
            stop = min(brake_end, self.path[-1][0])
            middle = tuple(p for p in self.path if self.s < p[0] < stop)
            plan = ((self.s, self.d), *middle, (stop, self.planned_offset(stop)))
        self.path = plan
        self._stations = tuple(p[0] for p in self.path)
        end = self.path[-1][0]
        self.stop_s = end if end < self.road.length else None

    def _set_status(self):
        remaining = self.path[-1][0] - self.s
        if remaining <= 0:
            self.speed = 0.0
            self.status = "finished" if self.stop_s is None else "stopped"
        elif remaining <= self.speed ** 2 / (2 * BRAKE_ACCEL) + EPS:
            self.status = "braking"
        else:
            self.status = "driving"

    def planned_offset(self, s):
        """Interpolate the current plan, clamping outside its station range."""
        i = bisect_right(self._stations, s)
        if i == 0:
            return self.path[0][1]
        if i == len(self.path):
            return self.path[-1][1]
        s0, d0 = self.path[i - 1]
        s1, d1 = self.path[i]
        return d0 + (d1 - d0) * ((s - s0) / (s1 - s0))

    def step(self, dt):
        """Advance simulated seconds, splitting at sensing and braking events."""
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt must be a finite, nonnegative number of seconds")
        while dt > 0 and self.status not in ("stopped", "finished"):
            end = self.path[-1][0]
            boundary = end
            if self._seen_count < len(self.road.obstacles):
                next_sight = self.road.obstacles[self._seen_count].s0 - LOOKAHEAD
                boundary = min(end, next_sight)
            speed = self.speed
            coast_end = max(self.s, end - speed * speed / (2 * BRAKE_ACCEL))
            coast_time = (coast_end - self.s) / speed
            if boundary <= coast_end:
                event_time = (boundary - self.s) / speed
            else:
                arrival_speed = math.sqrt(2 * BRAKE_ACCEL * (end - boundary))
                event_time = coast_time + (speed - arrival_speed) / BRAKE_ACCEL

            elapsed = min(dt, event_time)
            if elapsed <= coast_time:
                self.s += elapsed * speed
            else:
                self.speed = max(0.0, speed - BRAKE_ACCEL * (elapsed - coast_time))
                self.s = end - self.speed ** 2 / (2 * BRAKE_ACCEL)
            if elapsed == event_time:
                self.s = boundary
            self.d = self.planned_offset(self.s)
            dt -= elapsed

            if self.s == boundary and boundary < end:
                self._sense_and_plan()
            self._set_status()
