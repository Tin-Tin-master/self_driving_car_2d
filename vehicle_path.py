"""Right-hand lane reference for a no-slip bicycle's rear axle.

Input map points use the renderer's world units. Stations, coordinates returned
by pose(), and radii use meters. Heading is unwrapped and follows the map axes
(x to the right, y down). Positive curvature turns right.
"""
from bisect import bisect_right
from dataclasses import dataclass
import math


WORLD_PER_METRE = 3.0
_MIN_RADIUS = 5.5            # m, tight urban intersection (rear wheel path)
_SPIRAL_SLOPE = 0.048        # change in rear-path curvature per meter, 1/m²
_EPS = 1e-10


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    heading: float
    curvature: float


def _displacement(heading, curvature, slope, distance):
    """Integrate (cos heading, sin heading) along a unit-speed curve."""
    if slope == 0.0:
        half_angle = curvature * distance * .5
        chord = distance * (math.sin(half_angle) / half_angle if half_angle else 1.0)
        return chord * math.cos(heading + half_angle), chord * math.sin(heading + half_angle)

    # Eight-point Gauss-Legendre quadrature of the clothoid. The largest
    # heading change on one transition in this model is below 0.35 rad.
    x = y = 0.0
    half = distance * .5
    for node, weight in ((.1834346424956498, .3626837833783620),
                         (.5255324099163290, .3137066458778873),
                         (.7966664774136267, .2223810344533745),
                         (.9602898564975363, .1012285362903763)):
        for s in (half * (1.0 - node), half * (1.0 + node)):
            yaw = heading + s * (curvature + .5 * slope * s)
            x += weight * math.cos(yaw)
            y += weight * math.sin(yaw)
    return x * half, y * half


def _advance(pose, slope, length):
    dx, dy = _displacement(pose.heading, pose.curvature, slope, length)
    k = pose.curvature
    return Pose(pose.x + dx, pose.y + dy, pose.heading + length * (k + .5 * slope * length),
                k + slope * length)


def _turn(angle):
    """Symmetric spiral, optional circular arc, and spiral back to zero curvature."""
    rotation = abs(angle)
    if rotation < 1e-9:
        return (), 0.0
    slope = math.copysign(_SPIRAL_SLOPE, angle)
    peak = min(1.0 / _MIN_RADIUS, math.sqrt(rotation * _SPIRAL_SLOPE))
    ramp = peak / _SPIRAL_SLOPE
    arc = max(0.0, rotation / peak - ramp)
    pieces = [(ramp, slope)]
    if arc > _EPS:
        pieces.append((arc, 0.0))
    pieces.append((ramp, -slope))
    # Symmetry puts the end of the turn t metres beyond the intersection of
    # the lane tangents; its start is t metres before that intersection.
    endpoint = Pose(0, 0, 0, 0)
    for length, gradient in pieces:
        endpoint = _advance(endpoint, gradient, length)
    half = angle * .5
    trim = (endpoint.x * math.cos(half) + endpoint.y * math.sin(half)) / (2 * math.cos(half))
    return pieces, trim


class LanePath:
    """A non-reversing route with continuous position, tangent, and curvature."""

    def __init__(self, world_points, lane_offset_m=1.9):
        self._nodes = [(x / WORLD_PER_METRE, y / WORLD_PER_METRE) for x, y in world_points]
        if (len(self._nodes) < 2 or not math.isfinite(lane_offset_m)
                or any(not math.isfinite(v) for p in self._nodes for v in p)):
            raise ValueError("A lane path needs at least two finite points and a finite offset")
        self._axes = []
        for a, b in zip(self._nodes, self._nodes[1:]):
            x, y = b[0] - a[0], b[1] - a[1]
            length = math.hypot(x, y)
            if length < _EPS:
                raise ValueError("Consecutive route nodes coincide")
            self._axes.append((x / length, y / length))

        # Offset both street tangents onto their right lane. Their intersection
        # is the vertex for the fillet, not the center of the city junction.
        vertices, turns, trims = [], [], []
        for i, (x, y) in enumerate(self._nodes):
            u = self._axes[max(0, i - 1)]
            v = self._axes[min(i, len(self._axes) - 1)]
            dot = u[0] * v[0] + u[1] * v[1]
            cross = u[0] * v[1] - u[1] * v[0]
            if 1.0 + dot < 1e-6:
                raise ValueError("An immediate U-turn needs a separate maneuver")
            miter_factor = lane_offset_m / (1.0 + dot)
            vertices.append((x - miter_factor * (u[1] + v[1]), y + miter_factor * (u[0] + v[0])))
            pieces, trim = _turn(math.atan2(cross, dot))
            turns.append(pieces)
            trims.append(trim)

        self._starts, self._pieces = [], []
        node_stations = [0.0]
        self.length = 0.0
        self._end = Pose(*vertices[0], math.atan2(self._axes[0][1], self._axes[0][0]), 0.0)
        for i in range(1, len(vertices)):
            u = self._axes[i - 1]
            vx = vertices[i][0] - vertices[i - 1][0]
            vy = vertices[i][1] - vertices[i - 1][1]
            straight = vx * u[0] + vy * u[1] - trims[i - 1] - trims[i]
            if straight < -1e-8:
                raise ValueError("Street is too short for two feasible forward turns")
            self._append(max(0.0, straight), 0.0)
            node_stations.append(self.length + .5 * sum(d for d, _ in turns[i]))
            for distance, slope in turns[i]:
                self._append(distance, slope)
            # Mathematical endpoint curvature is zero. Avoid residual steering
            # drift after many consecutive turns from floating-point subtraction.
            self._end = Pose(self._end.x, self._end.y, self._end.heading, 0.0)
        self.node_stations = tuple(node_stations)

    def _append(self, length, slope):
        if length > _EPS:
            self._starts.append(self.length)
            self._pieces.append((self._end, length, slope))
            self._end = _advance(self._end, slope, length)
            self.length += length

    def pose(self, s):
        if s <= 0:
            return self._pieces[0][0]
        if s >= self.length:
            return self._end
        i = bisect_right(self._starts, s) - 1
        pose, _, slope = self._pieces[i]
        return _advance(pose, slope, s - self._starts[i])

    def edge_index(self, s):
        return max(0, min(len(self._axes) - 1, bisect_right(self.node_stations, s) - 1))

    def stop_station(self, node_index, setback_m):
        """Last approach rear-axle station at the requested incoming stop plane.

        Setback measures upstream from the intersection of street centerlines
        along the incoming axis. Include axle-to-bumper length in the setback
        if locating a vehicle nose. For setbacks inside the curved junction the
        result is the first crossing of the stop plane on this approach.
        """
        if not 0 < node_index < len(self._nodes) or not math.isfinite(setback_m) or setback_m < 0:
            raise ValueError("A stop plane needs an incoming street and a nonnegative setback")
        ux, uy = self._axes[node_index - 1]
        x, y = self._nodes[node_index]
        lo, hi = self.node_stations[node_index - 1:node_index + 1]

        def projected(s):
            p = self.pose(s)
            return (p.x - x) * ux + (p.y - y) * uy + setback_m

        if projected(lo) >= 0:
            return lo
        if projected(hi) <= 0:
            return hi
        for _ in range(35):
            mid = (lo + hi) * .5
            if projected(mid) < 0:
                lo = mid
            else:
                hi = mid
        return (lo + hi) * .5

    def curvature_limit(self, s0, s1):
        """Exact max |curvature| over an interval; each piece is linear in s."""
        low, high = sorted((min(self.length, max(0., s0)), min(self.length, max(0., s1))))
        i = max(0, bisect_right(self._starts, low) - 1)
        peak = 0.0
        while i < len(self._pieces) and self._starts[i] <= high:
            pose, length, slope = self._pieces[i]
            a = max(0., low - self._starts[i])
            b = min(length, high - self._starts[i])
            peak = max(peak, abs(pose.curvature + slope * a), abs(pose.curvature + slope * b))
            i += 1
        return peak
