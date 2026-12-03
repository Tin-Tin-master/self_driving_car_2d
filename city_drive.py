"""Lane traffic with rear-axle arc distance, shared SI dynamics and junction ownership."""
import math
import random
from bisect import bisect_left, bisect_right
from dataclasses import dataclass

from vehicle_path import LanePath, WORLD_PER_METRE
from vehicle_dynamics import (DEFAULT_SPEC, VehicleState, advance_vehicle,
                              steer_for_curvature, stopping_distance)


FIXED_DT = 1 / 30
CAR_LENGTH = DEFAULT_SPEC.length
BODY_FORWARD = CAR_LENGTH / 2 - DEFAULT_SPEC.rear_overhang
NOSE = DEFAULT_SPEC.nose
# The painted crossing starts about seven metres before the intersection.
STOP_PLANE = 7.4 + NOSE
RELEASE = 10.5


@dataclass(frozen=True)
class Gate:
    node: int
    enter: float
    release: float
    movement: tuple
    horizontal: bool


class Driver:
    """Physical state at the rear axle, world coordinates at the geometric body center."""
    def __init__(self, city, route, role, cruise, start_station=0., end_margin=0.):
        self.role, self.route, self.cruise = role, tuple(route), cruise
        self.lane = LanePath([city.nodes[node] for node in route])
        self.motion = VehicleState(s=start_station)
        self.destination = self.lane.length - end_margin
        self.reason = "driving"
        self.leader_id = self.leader_gap = self.lead_speed = None
        self.gates = []
        for i, node in enumerate(route[1:-1], 1):
            a, b = city.nodes[route[i-1]], city.nodes[node]
            gate = Gate(node, self.lane.stop_station(i, STOP_PLANE),
                        self.lane.node_stations[i] + RELEASE, tuple(route[i-1:i+2]),
                        abs(b[0]-a[0]) >= abs(b[1]-a[1]))
            self.gates.append(gate)
        self.next_gate = bisect_left([g.enter for g in self.gates], start_station)
        self._preview = []
        # Piecewise upper bounds on curvature for the upcoming speed plan. The
        # grid is for anticipation only; pose and steering use the analytic curve.
        step = 2.
        for i in range(math.ceil(self.lane.length / step)):
            distance = i * step
            curve = self.lane.curvature_limit(distance, distance + step)
            if curve > 1e-8:
                self._preview.append((distance, curve))
        self._preview_stations = [s for s, _ in self._preview]
        self.sync()

    def curves(self):
        i = bisect_right(self._preview_stations, self.station - 2.)
        j = bisect_left(self._preview_stations, self.station + 55., lo=i)
        return [(max(0., s - self.station), k) for s, k in self._preview[i:j]]

    def sync(self):
        self.station, self.speed, self.acceleration = self.motion.s, self.motion.v, self.motion.a
        pose = self.lane.pose(self.station)
        self.rear_xy = pose.x, pose.y
        self.heading, self.curvature = pose.heading, pose.curvature
        self.x = WORLD_PER_METRE * (pose.x + BODY_FORWARD * math.cos(self.heading))
        self.y = WORLD_PER_METRE * (pose.y + BODY_FORWARD * math.sin(self.heading))
        self.yaw_rate = self.speed * self.curvature
        self.lateral_acceleration = self.speed * self.yaw_rate
        self.steer = steer_for_curvature(self.curvature)
        self.segment = self.lane.edge_index(self.station)

    @property
    def stopped_at_goal(self):
        return self.destination - self.station < .04 and self.speed == 0.


def _lead_route(city, main):
    # The lead car drives beyond B so a stopped vehicle never occupies B's berth.
    route = list(main)
    at = main[-1]
    choices = [n for n in city.neighbors[at] if n != main[-2]]
    ax, ay = city.nodes[main[-2]]
    bx, by = city.nodes[at]
    # Prefer a straight departure before adding a second block if available.
    def alignment(n):
        x, y = city.nodes[n]
        return ((x-bx)*(bx-ax) + (y-by)*(by-ay)) / city.distance(n, at)
    if choices:
        nxt = max(choices, key=lambda n: (n not in main, alignment(n)))
        route.append(nxt)
        more = [n for n in city.neighbors[nxt] if n not in route]
        if more:
            route.append(more[0])
    return route


def _cross_route(city, main, excluded):
    # Enter from an actual side street and preferably continue to another
    # side street. At a T-intersection depart in the opposing traffic lane.
    for i in range(1, len(main)-1):
        b = main[i]
        sides = [n for n in city.neighbors[b] if n not in excluded]
        if not sides:
            continue
        incoming = sides[0]
        outgoing = sides[-1] if len(sides) > 1 else main[i-1]
        return [incoming, b, outgoing]
    return None


def _background_routes(city, excluded, rng):
    # Allocate different neighborhood blocks to cruising cars. Their paths
    # follow existing streets, with real turns and signals at interior nodes.
    # Multi-block drives avoid the instantaneous U-turns of waypoint shuttles.
    free = set(city.nodes) - excluded
    routes = []
    while len(routes) < 6:
        best = []
        for _ in range(22):
            if not free:
                break
            node = rng.choice(sorted(free))
            route = [node]
            for _ in range(rng.randint(4, 9)):
                candidates = [n for n in city.neighbors[route[-1]] if n in free and n not in route]
                if not candidates:
                    break
                route.append(rng.choice(candidates))
            if len(route) > len(best):
                best = route
        if len(best) < 2:
            break
        routes.append(best)
        free.difference_update(best)
    return routes


class CityDrive:
    """A fixed-step homogeneous fleet. Each integration tick reads one common snapshot."""
    def __init__(self, city):
        self.city = city
        self.time = 0.
        self.events = [(0., "start")]
        self.route = city.route(city.start, city.goal)
        self.state = "driving"
        self._make_fleet()
        self.initial_length = self.ego.destination * WORLD_PER_METRE
        self._locks = {}
        self.actors = []  # The legacy scene builder only uses these for curbside U-turn bays.
        self.finished = False
        self._approaches = {}
        self._index_shared_lanes()
        self._sense_traffic()

    def _make_fleet(self):
        city = self.city
        self.ego = Driver(city, self.route, "ego", 12.)
        lead_route = _lead_route(city, self.route)
        lead = Driver(city, lead_route, "lead", 8., start_station=16., end_margin=7.)
        self.cars = [self.ego, lead]
        self._cross = None
        excluded = set(lead_route)
        cross = _cross_route(city, self.route, excluded)
        if cross:
            crosscar = Driver(city, cross, "traffic", 8.5, end_margin=13.)
            self.cars.append(crosscar)
            self._cross = crosscar
            excluded.update(cross)
        rng = random.Random(city.seed ^ 0x4C41)
        for index, route in enumerate(_background_routes(city, excluded, rng)):
            self.cars.append(Driver(city, route, "traffic", rng.uniform(8., 11.), end_margin=12.))
            if index == 0 and len(route) >= 3:
                # Two local drivers share a street, then the slower driver at
                # the front parks farther down the last block. Both sense traffic.
                self.cars.append(Driver(city, route, "traffic", 7.4, start_station=16., end_margin=4.))

    def _index_shared_lanes(self):
        self._shared = {}
        # Match directed lanes even when routes start at different nodes.
        # A junction crossing or an oncoming lane is handled independently.
        for driver in self.cars:
            self._shared[driver] = []
            edges = list(zip(driver.route, driver.route[1:]))
            for j, other in enumerate(self.cars):
                if driver is other:
                    continue
                other_edges = dict((edge, i) for i, edge in enumerate(zip(other.route, other.route[1:])))
                start = end = offset = None
                for i, edge in enumerate(edges + [None]):
                    k = other_edges.get(edge)
                    if start is not None and (k is None or k-i != offset):
                        self._shared[driver].append((j, start, end, offset))
                        start = None
                    if k is not None:
                        if start is None:
                            start, offset = i, k-i
                        end = i

    @property
    def remaining(self):
        return max(0., self.ego.destination - self.ego.station) * WORLD_PER_METRE

    @property
    def distance_travelled(self):
        return self.ego.station * WORLD_PER_METRE

    @property
    def path(self):
        return self.route[-1:] if self.finished else self.route[self.ego.segment:]

    @property
    def visited(self):
        return self.route[:] if self.finished else self.route[:self.ego.segment+1]

    def light_state(self, node, horizontal=True):
        if node not in self.city.lights:
            return "green"
        # Green and amber are separated from the opposing phase by all-red time.
        # 10 s green, 4 s amber and 1 s all-red in each 15 s half cycle.
        # Amber covers the approach vehicle that can no longer make a service stop.
        shift = (node * .731 + (self.city.seed % 731) * .113) % 30.
        phase = (self.time + shift + (0 if horizontal else 15.)) % 30.
        return "green" if phase < 10. else ("amber" if phase < 14.0 else "red")

    def _signals_and_priorities(self):
        """Request a zone before the braking point; cross on a permissive signal."""
        for node, held in list(self._locks.items()):
            keeping = []
            for driver, gate in held:
                available = gate.enter - driver.station
                light = self.light_state(node, gate.horizontal)
                # A grant that has not been used (e.g. a queue on green)
                # expires when the approach closes. An already crossed
                # stop line confers priority to clear the intersection.
                stop = stopping_distance(driver.speed, driver.acceleration)
                can_stop = available >= stop - 1e-6
                expired = available >= -1e-6 and light != "green" and can_stop
                if driver.station < gate.release and not expired:
                    keeping.append((driver, gate))
            if keeping:
                self._locks[node] = keeping
            else:
                del self._locks[node]
        requests, approaches = [], {}
        for i, driver in enumerate(self.cars):
            if driver.next_gate == len(driver.gates):
                continue
            gate = driver.gates[driver.next_gate]
            if driver.station > gate.enter + 1e-6:
                driver.next_gate += 1
                if driver.next_gate == len(driver.gates):
                    continue
                gate = driver.gates[driver.next_gate]
            distance = gate.enter - driver.station
            if gate.enter > driver.destination or distance > 65.:
                continue
            if any(owner is driver for owner, _ in self._locks.get(gate.node, ())):
                continue
            approaches[driver] = (gate, distance)
            if self.light_state(gate.node, gate.horizontal) != "green":
                continue
            needed = stopping_distance(driver.speed, driver.acceleration) + 3.
            if distance <= max(7., needed):
                eta = max(0., distance) / max(1., driver.speed)
                requests.append((eta, distance, i, driver, gate))
        for _, _, _, driver, gate in sorted(requests):
            held = self._locks.get(gate.node, [])
            if any(token.movement != gate.movement for _, token in held):
                continue
            self._locks.setdefault(gate.node, []).append((driver, gate))
            del approaches[driver]
        self._approaches = approaches

    def _sense_traffic(self):
        for driver in self.cars:
            best_gap = math.inf
            driver.leader_id = driver.leader_gap = driver.lead_speed = None
            for j, first, last, offset in self._shared[driver]:
                other = self.cars[j]
                k = other.segment - offset
                if not first <= driver.segment <= k <= last:
                    continue
                # On an identical route the rear-axle stations differ only by
                # the length of the shared prefix. For a merging street or
                # a differing approach curve, project onto our own arc.
                if first == 0 and offset == 0 and (k < last or driver.route == other.route):
                    ahead = other.station - driver.station
                else:
                    start = driver.lane.node_stations[k]
                    s = start + other.station - other.lane.node_stations[other.segment]
                    for _ in range(3):
                        pose = driver.lane.pose(s)
                        dx, dy = other.rear_xy[0]-pose.x, other.rear_xy[1]-pose.y
                        tangent = dx*math.cos(pose.heading) + dy*math.sin(pose.heading)
                        s = max(start-3., min(driver.lane.node_stations[k+1]+3., s+tangent))
                        if abs(tangent) < .001:
                            break
                    pose = driver.lane.pose(s)
                    if (math.dist(other.rear_xy, (pose.x, pose.y)) > DEFAULT_SPEC.width
                            or math.cos(pose.heading-other.heading) < .75):
                        continue
                    ahead = s - driver.station
                gap = ahead - CAR_LENGTH
                if ahead > 0. and gap < min(85., best_gap):
                    best_gap = gap
                    driver.leader_gap, driver.lead_speed, driver.leader_id = gap, other.speed, j

    def _command(self, driver):
        distance = driver.destination - driver.station
        reason = "driving"
        approach = self._approaches.get(driver)
        if approach:
            gate, to_gate = approach
            held = self._locks.get(gate.node, ())
            conflict = any(other.movement != gate.movement for _, other in held)
            red = self.light_state(gate.node, gate.horizontal) != "green"
            if (conflict or red) and to_gate < distance:
                distance = to_gate
                if to_gate < max(12., stopping_distance(driver.speed, driver.acceleration) + 8.):
                    reason = "signal" if red else "traffic"
        distance, reason = self._incident_limit(driver, distance, reason)
        gap, lead_speed = driver.leader_gap, driver.lead_speed
        if reason == "driving" and gap is not None and gap < 4. + driver.speed * 2.2:
            reason = "following"
        motion = advance_vehicle(driver.motion, self._dt, desired_speed=self._desired_speed(driver),
                                 curvature=driver.curvature, upcoming_curves=driver.curves(),
                                 stop_distance=max(0., distance), lead_gap=gap,
                                 lead_speed=lead_speed or 0.)
        return motion, reason

    def _desired_speed(self, driver):
        return driver.cruise

    def _incident_limit(self, driver, distance, reason):
        return distance, reason

    def _tick(self, dt):
        self._dt = dt
        self._signals_and_priorities()
        updates = [self._command(driver) for driver in self.cars]
        for driver, (motion, reason) in zip(self.cars, updates):
            driver.motion = motion
            driver.sync()
            driver.reason = "arrived" if driver.stopped_at_goal else reason
        self._sense_traffic()
        self.time += dt
        self.finished = self.ego.stopped_at_goal
        state = self.ego.reason
        if self.state != state:
            self.events.append((round(self.time, 3), state))
        self.state = state

    def step(self, dt=FIXED_DT):
        if not math.isfinite(dt) or dt < 0.:
            raise ValueError("City time step must be finite and nonnegative")
        while dt > 1.e-10 and not self.finished:
            h = min(FIXED_DT, dt)
            self._tick(h)
            dt -= h
