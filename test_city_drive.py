"""End-to-end checks on the actual SI vehicle poses and the browser recording."""
import itertools
import math
import unittest

from city_drive import CityDrive
from city_map import make_city
from city_recording import record_trip
from vehicle_dynamics import DEFAULT_SPEC

DT = 1 / 30
WORLD_UNITS_PER_METRE = 3
HALF_LENGTH = DEFAULT_SPEC.length / 2
HALF_WIDTH = DEFAULT_SPEC.width / 2


def body_axes(car):
    c, s = math.cos(car.heading), math.sin(car.heading)
    return ((c, s), (-s, c))


def body_corners(car):
    (fx, fy), (rx, ry) = body_axes(car)
    x, y = car.x / WORLD_UNITS_PER_METRE, car.y / WORLD_UNITS_PER_METRE
    return [(x + nose * fx + side * rx, y + nose * fy + side * ry)
            for nose in (-HALF_LENGTH, HALF_LENGTH) for side in (-HALF_WIDTH, HALF_WIDTH)]


def overlap(a, b):
    """Separating-axis test on oriented body rectangles, including stopped cars."""
    dx = (b.x - a.x) / WORLD_UNITS_PER_METRE
    dy = (b.y - a.y) / WORLD_UNITS_PER_METRE
    if dx * dx + dy * dy >= 4 * (HALF_LENGTH ** 2 + HALF_WIDTH ** 2):
        return False
    first = body_axes(a)
    second = body_axes(b)
    for nx, ny in first + second:
        along = abs(dx * nx + dy * ny)
        limit = 0.0
        for forward, right in (first, second):
            limit += HALF_LENGTH * abs(forward[0] * nx + forward[1] * ny)
            limit += HALF_WIDTH * abs(right[0] * nx + right[1] * ny)
        if along >= limit:
            return False
    return True


class CityDriveTests(unittest.TestCase):
    def test_full_trips_keep_all_bodies_separate_and_stop_at_goal(self):
        for seed in (17, 42):
            with self.subTest(seed=seed):
                sim = CityDrive(make_city(seed))
                self.assertGreaterEqual(len(sim.cars), 3)
                last = {}
                moved = set()
                for _ in range(round(240 / DT)):
                    for index, car in enumerate(sim.cars):
                        if car.speed > 1:
                            moved.add(index)
                        if index in last:
                            s0, v0, h0 = last[index]
                            ds = car.station - s0
                            # Integrating nonnegative, smoothly varying velocity bounds arc travel.
                            self.assertGreaterEqual(ds, -1e-8)
                            self.assertLessEqual(abs(ds - DT * (v0 + car.speed) / 2), .004,
                                                 (seed, sim.time, index, ds))
                            dv = (car.speed - v0) / DT
                            self.assertTrue(-6.501 < dv < 2.001, (seed, sim.time, index, dv))
                            turn = math.remainder(car.heading - h0, 2 * math.pi)
                            self.assertLessEqual(abs(turn), .07, (seed, sim.time, index, turn))
                        last[index] = (car.station, car.speed, car.heading)
                    for i, j in itertools.combinations(range(len(sim.cars)), 2):
                        self.assertFalse(overlap(sim.cars[i], sim.cars[j]), (seed, sim.time, i, j))
                    if sim.finished:
                        break
                    sim.step(DT)
                self.assertTrue(sim.finished, (seed, sim.time))
                self.assertEqual(sim.state, 'arrived')
                self.assertAlmostEqual(sim.cars[0].speed, 0)
                self.assertEqual(sim.visited[-1], sim.city.goal)
                self.assertEqual(moved, set(range(len(sim.cars))))

    def test_other_traffic_follows_a_real_leader_and_reports_current_gap(self):
        sim = CityDrive(make_city(17))
        phases = set()
        for _ in range(round(240 / DT)):
            if sim.finished:
                break
            sim.step(DT)
            for car in sim.cars:
                if car.leader_id is None:
                    self.assertIsNone(car.leader_gap)
                    continue
                leader = sim.cars[car.leader_id]
                self.assertIsNot(car, leader)
                self.assertAlmostEqual(car.lead_speed, leader.speed)
                # Two vehicles starting on this same path share a station origin.
                if car.route == leader.route:
                    expected = leader.station - car.station - DEFAULT_SPEC.length
                    self.assertAlmostEqual(car.leader_gap, expected, places=6)
                    if car.reason == 'following' and car.speed > .2:
                        if car.acceleration < -.1:
                            phases.add('braking')
                        if car.acceleration > .1:
                            phases.add('accelerating')
        self.assertEqual(phases, {'braking', 'accelerating'})

    def test_cars_do_not_enter_on_red_after_an_earlier_green(self):
        # These routes exercised a moving approach and a car that had
        # obtained a green reservation while it was still behind a queue.
        for seed in (0, 22, 62):
            with self.subTest(seed=seed):
                sim = CityDrive(make_city(seed))
                pending = [(car, gate) for car in sim.cars for gate in car.gates
                           if gate.node in sim.city.lights and car.station < gate.enter]
                crossed = 0
                for _ in range(round(240 / DT)):
                    if sim.finished:
                        break
                    before = [(car, gate, sim.light_state(gate.node, gate.horizontal))
                              for car, gate in pending]
                    sim.step(DT)
                    pending = []
                    for car, gate, previous_color in before:
                        # A wheel stationary exactly at the line is not a crossing.
                        if car.station <= gate.enter + .02:
                            pending.append((car, gate))
                            continue
                        crossed += 1
                        color = sim.light_state(gate.node, gate.horizontal)
                        self.assertFalse(previous_color == color == 'red',
                                         (seed, sim.time, car.role, gate.node, car.speed))
                self.assertTrue(sim.finished)
                self.assertGreater(crossed, 0)

    def test_recorder_keeps_ego_and_traffic_si_observations(self):
        trip = record_trip(17, "dynamics")
        self.assertEqual(trip["scenario"], "dynamics")
        frames = trip["frames"]
        self.assertEqual(frames[-1]["state"], "arrived")
        self.assertEqual(frames[-1]["speedMps"], 0.0)
        braking_while_following = False
        turns = set()
        for i, frame in enumerate(frames):
            self.assertAlmostEqual(frame["speed"], 3 * frame["speedMps"], delta=.012)
            if i:
                self.assertGreater(frame["t"], frames[i - 1]["t"])
            for observation in [frame, *frame["actors"]]:
                for field in ("speedMps", "accelMps2", "steerRad", "yawRateRadS", "lateralAccelMps2"):
                    self.assertTrue(math.isfinite(observation[field]), field)
                if abs(observation["steerRad"]) > .10 and observation["speedMps"] > .5:
                    turns.add(observation["role"])
                self.assertAlmostEqual(observation["lateralAccelMps2"],
                                       observation["speedMps"] * observation["yawRateRadS"], delta=.025)
            if frame["gapM"] is not None:
                self.assertGreater(frame["gapM"], 0)
                if frame["accelMps2"] < -.1 and frame["state"] in ("following", "traffic"):
                    braking_while_following = True
        self.assertTrue(braking_while_following)
        self.assertIn(frames[0]["role"], turns)
        self.assertGreaterEqual(len(turns), 2)


if __name__ == "__main__":
    unittest.main()
