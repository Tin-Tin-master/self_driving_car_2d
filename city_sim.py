"""Deterministic movement, intersection signals and encounters on a city street graph."""
from dataclasses import dataclass, field
import math
import random

from city_map import edge_key

FIXED_DT = 1 / 30
SCENARIOS = ("mixed", "traffic", "pedestrian", "animal", "collapse", "clear")
CRUISE = 61.0
ACCELERATION = 46.0
BRAKING = 103.0
SIGNAL_STOP = 28.0  # Vehicle center; the 7-pixel nose stays behind the crosswalk.


def unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    return dx / length, dy / length


def point(origin, axis, forward, side=0.0):
    ux, uy = axis
    return (origin[0] + forward * ux - side * uy,
            origin[1] + forward * uy + side * ux)


@dataclass
class Actor:
    kind: str
    waypoints: tuple
    pace: float
    loop: bool = False
    delay: float = 0.0
    active: bool = True
    parked: bool = False
    segment: int = 0
    street: tuple | None = None
    junction: int | None = None
    approaches: tuple = ()
    horizontal: bool = False
    committed: bool = False
    x: float = field(init=False)
    y: float = field(init=False)
    heading: float = field(init=False)

    def __post_init__(self):
        self.x, self.y = self.waypoints[0]
        ux, uy = unit(self.waypoints[0], self.waypoints[1])
        self.heading = math.atan2(uy, ux)

    def step(self, dt, may_enter=True):
        if not self.active or self.parked:
            return
        waiting = min(dt, self.delay)
        self.delay -= waiting
        distance = (dt - waiting) * self.pace
        while distance > 1e-10:
            if self.junction is not None and self.segment == 1 and not self.committed:
                if not may_enter:
                    break
                self.committed = True
            target = self.waypoints[(self.segment + 1) % len(self.waypoints)]
            dx, dy = target[0] - self.x, target[1] - self.y
            remaining = math.hypot(dx, dy)
            if remaining > 1e-8:
                self.heading = math.atan2(dy, dx)
            if distance < remaining:
                self.x += dx * distance / remaining
                self.y += dy * distance / remaining
                break
            self.x, self.y = target
            self.segment = (self.segment + 1) % len(self.waypoints)
            distance -= remaining
            if not self.loop and self.segment == len(self.waypoints) - 1:
                self.active = False
                break


class CitySim:
    def __init__(self, city, scenario="mixed"):
        if scenario not in SCENARIOS:
            raise ValueError(f"Unknown city scenario: {scenario}")
        self.city, self.scenario = city, scenario
        self.cruise_speed = CRUISE
        self.rng = random.Random(city.seed ^ 0x43A7B)
        self.path = city.route(city.start, city.goal)
        self.initial_length = sum(city.distance(a, b) for a, b in zip(self.path, self.path[1:]))
        self.x, self.y = city.nodes[city.start]
        self.heading = self.speed = self.time = self.distance_travelled = self.progress = 0.0
        self.visited = [city.start]
        self.blocked = set()
        self.closure_times = {}
        self.reroutes = self.encounters = 0
        self.state = "driving"
        self.events = [(0.0, "start")]
        self.actors = []
        self._conflict = None
        self._reroute_until = 0.0
        self._cleared_light = False
        self._traffic_priority = False
        self._schedule = self._plan_encounters()
        self._populate_streets()
        if len(self.path) < 2:
            self._finish()
        else:
            self._sync_pose()

    @property
    def finished(self):
        return self.state in ("no_route", "arrived")

    @property
    def remaining(self):
        if len(self.path) < 2:
            return 0.0
        return sum(self.city.distance(a, b) for a, b in zip(self.path, self.path[1:])) - self.progress

    def _phase(self, node, horizontal):
        offset = (node * 0.731 + (self.city.seed % 731) * 0.113) % 12.0
        return (self.time + offset + (0 if horizontal else 6.0)) % 12.0

    def light_state(self, node, horizontal=True):
        if node not in self.city.lights:
            return "green"
        # Each direction gets green, amber, then an all-red clearance before the other moves.
        phase = self._phase(node, horizontal)
        if phase < 4.55:
            return "green"
        return "amber" if phase < 5.5 else "red"

    def _event(self, name):
        self.events.append((round(self.time, 3), name))

    def _plan_encounters(self):
        # Leave the final edge free of generated closures. A through junction is also
        # a better place for crossing traffic than either end of the journey.
        slots = list(range(max(0, len(self.path) - 2)))
        if not slots or self.scenario == "clear":
            return {}
        if self.scenario != "mixed":
            if self.scenario == "traffic":
                junctions = [i for i in slots if len(self.city.neighbors[self.path[i + 1]]) >= 3]
                slots = junctions or slots
            return {self.rng.choice(slots[:min(3, len(slots))]): self.scenario}

        count = self.rng.randint(min(2, len(slots)), min(5, len(slots)))
        chosen = sorted(self.rng.sample(slots, count))
        kinds = ["traffic", "pedestrian", "animal"]
        self.rng.shuffle(kinds)
        kinds = [kinds[i % 3] for i in range(count)]
        if self.rng.random() < .46:
            kinds[self.rng.randrange(count)] = "collapse"
        return dict(zip(chosen, kinds))

    def _populate_streets(self):
        if self.scenario == "clear":
            return
        # Local traffic uses lanes around neighborhood islands. Its U-turns stay back
        # from the junction. A crossing car is generated on the player's approach.
        original = {edge_key(a, b) for a, b in zip(self.path, self.path[1:])}
        streets = sorted(self.city.edges - original)
        if not streets:
            return
        self.rng.shuffle(streets)
        count = min(len(streets), self.rng.randint(5, 12))
        for i, (a, b) in enumerate(streets[:count]):
            origin, end = self.city.nodes[a], self.city.nodes[b]
            axis = unit(origin, end)
            length = self.city.distance(a, b)
            if i % 3 == 2:
                side = self.rng.choice((-20, 20))
                waypoints = (point(origin, axis, 24, side), point(origin, axis, length - 24, side))
                kind, pace = "pedestrian", self.rng.uniform(4, 7)
            else:
                # These neighborhood shuttles turn out toward a curbside bay at
                # each end, keeping the centerline clear throughout the turn.
                curb = 1 if i % 2 else -1
                corners = ((31, 11), (length - 31, 11), (length - 23, 13.2),
                           (length - 23, 15), (length - 31, 12),
                           (31, 12), (23, 15), (23, 13.2))
                waypoints = tuple(point(origin, axis, q, side * curb) for q, side in corners)
                kind, pace = "car", self.rng.uniform(12, 22)
            actor = Actor(kind, waypoints, pace, loop=True, street=edge_key(a, b))
            actor.step(self.rng.uniform(0, 8))
            self.actors.append(actor)

    def _sync_pose(self):
        a, b = self.path[:2]
        origin, end = self.city.nodes[a], self.city.nodes[b]
        axis = unit(origin, end)
        self.x, self.y = point(origin, axis, self.progress)
        self.heading = math.atan2(axis[1], axis[0])

    def close_street(self, a, b):
        """Close an actual street and replan without moving the vehicle to a different node."""
        edge = edge_key(a, b)
        if edge not in self.city.edges:
            raise ValueError(f"No street between {a} and {b}")
        if edge in self.blocked:
            return
        self.blocked.add(edge)
        self.closure_times[edge] = self.time
        self._event("collapse")
        # Local vehicles on a newly closed street pull up where the closure found them.
        for actor in self.actors:
            if actor.loop and actor.street == edge:
                actor.parked = True
        if self.finished or not any(edge_key(u, v) == edge for u, v in zip(self.path, self.path[1:])):
            return
        u, v = self.path[:2]
        length = self.city.distance(u, v)
        if self.progress < 1e-9:
            self.path = self.city.route(u, self.city.goal, self.blocked)
            if len(self.path) < 2:
                self.speed = 0.0
                self._finish()
                return
        else:
            # If rubble is ahead on our current street, retrace the undamaged portion.
            if edge_key(u, v) == edge and self.progress < length / 2:
                u, v = v, u
                self.progress = length - self.progress
                self.speed = 0.0
            detour = self.city.route(v, self.city.goal, self.blocked)
            self.path = [u] + (detour or [v])
        if self.path[-1] == self.city.goal:
            self.reroutes += 1
            self._event("rerouted")
            self._reroute_until = self.time + 1.3
            self.state = "rerouting"
        self._sync_pose()

    def _crossing_traffic(self, a, b):
        nodes = self.city.nodes
        center = nodes[b]
        # Enter from a side street and continue along the best aligned exit. At a
        # T-junction a car can turn. All waypoints remain on actual streets.
        candidates = [n for n in self.city.neighbors[b] if n != a and edge_key(n, b) not in self.blocked]
        if not candidates:
            return None
        axis = unit(nodes[a], center)
        def dot(n, direction):
            vx, vy = unit(center, nodes[n])
            return vx * direction[0] + vy * direction[1]
        incoming = min(candidates, key=lambda n: abs(dot(n, axis)))
        side = unit(center, nodes[incoming])
        exits = [n for n in self.city.neighbors[b] if n != incoming and edge_key(n, b) not in self.blocked]
        if not exits:
            return None
        outgoing = min(exits, key=lambda n: dot(n, side))
        after = unit(center, nodes[outgoing])
        # The stop line is a waypoint; the car may leave it only with a green
        # approach signal and a clear intersection.
        points = (point(center, side, SIGNAL_STOP + 21, -10), point(center, side, SIGNAL_STOP, -10),
                  center, point(center, after, 30, 10))
        return Actor("car", points, self.rng.uniform(9.5, 13), junction=b,
                     approaches=(incoming, outgoing), horizontal=abs(side[0]) >= abs(side[1]))

    def _trigger(self, kind, length):
        if kind == "collapse":
            if len(self.path) > 2:
                self.encounters += 1
                self.close_street(*self.path[1:3])
            return
        a, b = self.path[:2]
        axis = unit(self.city.nodes[a], self.city.nodes[b])
        if kind == "traffic":
            actor = self._crossing_traffic(a, b)
            if actor is None:
                return
        else:
            center = point(self.city.nodes[a], axis, .64 * length)
            sign = self.rng.choice((-1, 1))
            width = 22 if kind == "pedestrian" else 26
            points = (point(center, axis, 0, sign * width), point(center, axis, 0, -sign * width))
            pace = self.rng.uniform(6, 9) if kind == "pedestrian" else self.rng.uniform(11, 14)
            actor = Actor(kind, points, pace, delay=.25)
            self._conflict = (actor, .64 * length - 13, kind)
        self.actors.append(actor)
        self.encounters += 1
        self._event(kind)

    def _finish(self):
        self.state = "arrived" if self.visited[-1] == self.city.goal else "no_route"
        self._event(self.state)
        self.speed = 0.0

    def _advance_node(self):
        self.visited.append(self.path[1])
        self.path = self.path[1:]
        self.progress = 0.0
        self._cleared_light = False
        self._traffic_priority = False
        self._conflict = None
        if len(self.path) < 2:
            self._finish()
        else:
            self._sync_pose()

    def step(self, dt=FIXED_DT):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("City time step must be finite and nonnegative")
        while dt > 1e-10 and not self.finished:
            part = min(dt, FIXED_DT)
            self._tick(part)
            dt -= part

    def _tick(self, dt):
        self.time += dt
        a, b = self.path[:2]
        for actor in self.actors:
            may_enter = True
            if actor.active and actor.junction is not None and not actor.committed:
                node = actor.junction
                ego_crossing = (node == b and (self._cleared_light or self._traffic_priority)) or (
                    node == a and self.progress < 32)
                may_enter = self.light_state(node, actor.horizontal) == "green" and not ego_crossing
            actor.step(dt, may_enter)

        length = self.city.distance(a, b)
        number = len(self.visited) - 1
        if number in self._schedule and self.progress >= .24 * length:
            self._trigger(self._schedule.pop(number), length)

        stop_at = length if len(self.path) == 2 else math.inf
        reason = "driving"
        remaining = length - self.progress
        sx, sy = self.city.nodes[a]
        ex, ey = self.city.nodes[b]
        horizontal = abs(ex - sx) >= abs(ey - sy)
        light = self.light_state(b, horizontal)
        if not self._cleared_light and b in self.city.lights:
            if light == "green" and remaining <= SIGNAL_STOP:
                self._cleared_light = True
            elif light != "green" and remaining < SIGNAL_STOP + 46:
                stop_at, reason = length - SIGNAL_STOP, "signal"

        if self._conflict:
            actor, line, kind = self._conflict
            if not actor.active:
                self._conflict = None
            elif line <= stop_at:
                stop_at, reason = line, kind

        # A detour can return us to a junction from a different street while a
        # previously seen car is still crossing. The reservation belongs to the
        # actual moving car and junction, independently of the planned journey.
        for car in self.actors:
            if not car.active or car.junction != b:
                continue
            line = length - (53 if a in car.approaches else 25)
            if line > stop_at:
                continue
            if b not in self.city.lights or car.committed:
                stop_at, reason = line, "traffic"
                continue
            green_left = 4.55 - self._phase(b, horizontal)
            clear_time = ((self.cruise_speed - self.speed) / ACCELERATION
                          + (remaining + 40) / self.cruise_speed)
            can_pass = green_left > clear_time and self.light_state(b, car.horizontal) != "green"
            if can_pass and self.progress + self.cruise_speed * dt >= line:
                self._traffic_priority = True
            if not (can_pass or self._traffic_priority or self._cleared_light):
                stop_at, reason = line, ("signal" if light != "green" else "traffic")

        old_state = self.state
        self.state = "rerouting" if reason == "driving" and self.time < self._reroute_until else reason
        if self.state == "signal" and old_state != "signal":
            self._event("red_light")
        elif old_state == "signal" and light == "green":
            self._event("green_light")
        elif old_state in ("traffic", "pedestrian", "animal") and self.state == "driving":
            self._event("resumed")

        clearance = max(0.0, stop_at - self.progress)
        advance, self.speed = self._movement(clearance, remaining, dt)
        self.progress += advance
        self.distance_travelled += advance
        self._sync_pose()
        if length - self.progress <= 1e-8:
            self._advance_node()

    def _movement(self, clearance, remaining, dt):
        target_speed = min(self.cruise_speed, math.sqrt(2 * BRAKING * clearance))
        if self.speed < target_speed:
            new_speed = min(target_speed, self.speed + ACCELERATION * dt)
        else:
            new_speed = max(target_speed, self.speed - BRAKING * dt)
        advance = min((self.speed + new_speed) * .5 * dt, clearance, remaining)
        return advance, 0.0 if advance >= clearance - 1e-8 else new_speed
