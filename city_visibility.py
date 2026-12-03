"""Controlled pedestrian crossing with finite simulated sight range and response time."""
import math

from city_sim import Actor, BRAKING, CRUISE, CitySim, point, unit


RANGES = {"clear": 105.0, "fog": 38.0}
HALF_ANGLE = math.radians(45)
REACTION_TIME = .30
NOSE = 7.0
WANTED_GAP = 6.0
SPAWN_TIME = .80


def visible(origin, heading, target, reach):
    """Sample a world point in a horizontal forward cone of radius reach."""
    dx, dy = target[0] - origin[0], target[1] - origin[1]
    distance = math.hypot(dx, dy)
    forward = dx * math.cos(heading) + dy * math.sin(heading)
    # Allow trigonometric/length round-off at the two inclusive boundaries.
    epsilon = 1e-12 * reach
    return 0 < distance <= reach + epsilon and forward + epsilon >= distance * math.cos(HALF_ANGLE)


def speed_limit(reach):
    """Choose v with room for response, braking, the car nose and a stand-off."""
    budget = max(0.0, reach * math.cos(HALF_ANGLE) - NOSE - WANTED_GAP)
    av = BRAKING * REACTION_TIME
    return min(CRUISE, math.sqrt(av * av + 2 * BRAKING * budget) - av)


class VisibilitySim(CitySim):
    def __init__(self, city, weather):
        if weather not in RANGES:
            raise ValueError(f"Unknown visibility condition: {weather}")
        # The ordinary clear-road scenario provides an identical city and signals,
        # with no other generated encounter to confound this crossing.
        super().__init__(city, "clear")
        self.scenario = "visibility"
        self.weather = weather
        self.sight_range = RANGES[weather]
        self.cruise_speed = speed_limit(self.sight_range)
        a, b = self.path[:2]
        self.crossing_edge = (a, b)
        origin = city.nodes[a]
        self.crossing_axis = unit(origin, city.nodes[b])
        self._station = .57 * city.distance(a, b)
        self.crossing_point = point(origin, self.crossing_axis, self._station)
        self.pedestrian = None
        self._observations = dict.fromkeys((
            "spawnedAt", "detectedAt", "detectedDistance", "detectedSpeed",
            "reactedAt", "stoppedAt", "stopGap", "resumedAt",
        ))

    def visibility_metrics(self):
        """Seconds from start, world pixels, and world pixels per simulated second."""
        return {
            "range": self.sight_range, "speedLimit": self.cruise_speed,
            "reactionDelay": REACTION_TIME, "crossingAt": list(self.crossing_point),
            **self._observations,
        }

    def _sample_crossing(self):
        obs = self._observations
        # Release the pedestrian on the experiment clock. Its speed, direction and
        # footpath depend on the seed but never on the weather or the ego vehicle.
        if self.pedestrian is None and self.time + 1e-9 >= SPAWN_TIME:
            side = -1 if self.city.seed % 2 else 1
            points = tuple(point(self.crossing_point, self.crossing_axis, 0, s)
                           for s in (side * 19, -side * 19))
            self.pedestrian = Actor("pedestrian", points, 5.0 + (self.city.seed % 4) * .25)
            self.actors.append(self.pedestrian)
            obs["spawnedAt"] = self.time
            self._event("pedestrian_spawn")
        actor = self.pedestrian
        if actor is None or not actor.active:
            return
        if obs["detectedAt"] is None:
            if not visible((self.x, self.y), self.heading, (actor.x, actor.y), self.sight_range):
                return
            obs["detectedAt"] = self.time
            obs["detectedDistance"] = math.hypot(actor.x - self.x, actor.y - self.y)
            obs["detectedSpeed"] = self.speed
            self._event("pedestrian_detected")
        if obs["reactedAt"] is None and self.time + 1e-9 >= obs["detectedAt"] + REACTION_TIME:
            self._conflict = (actor, self._station - NOSE - WANTED_GAP, "pedestrian")
            self.encounters += 1
            obs["reactedAt"] = self.time
            self._event("pedestrian")

    def _movement(self, clearance, remaining, dt):
        if self.state != "pedestrian":
            return super()._movement(clearance, remaining, dt)
        # Once the driver's delayed command takes effect, both conditions get
        # exactly the same brake. The resulting bumper position is measured.
        # Integrate the final partial tick up to rest, then hold for its remainder.
        moving_time = min(dt, self.speed / BRAKING)
        final_speed = max(0.0, self.speed - BRAKING * dt)
        advance = (self.speed + final_speed) * .5 * moving_time
        return advance, final_speed

    def _tick(self, dt):
        super()._tick(dt)
        # Observe only after both actor and vehicle have reached this tick's pose.
        # The resulting yielding command is used on the next integration interval.
        self._sample_crossing()
        obs = self._observations
        if obs["stoppedAt"] is None and self.state == "pedestrian" and self.speed == 0:
            obs["stoppedAt"] = self.time
            dx, dy = self.crossing_point[0] - self.x, self.crossing_point[1] - self.y
            obs["stopGap"] = dx * self.crossing_axis[0] + dy * self.crossing_axis[1] - NOSE
            self._event("pedestrian_stopped")
        if obs["stoppedAt"] is not None and obs["resumedAt"] is None and self.speed > 0:
            obs["resumedAt"] = self.time
