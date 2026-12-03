"""End-to-end checks on the recorded district, route updates and physical actors."""
from itertools import combinations
import math
import unittest

from city_map import edge_key
from real_drive import RealDrive
from real_map import make_real_city
from city_visibility import RANGES, REACTION_TIME
from test_city_drive import overlap
from vehicle_dynamics import DEFAULT_SPEC
from vehicle_path import WORLD_PER_METRE

DT = 1 / 30


def person_body_gap(car, walker):
    """Euclidean distance in metres from the actor centre to the car footprint."""
    dx = (walker.x - car.x) / WORLD_PER_METRE
    dy = (walker.y - car.y) / WORLD_PER_METRE
    c, s = math.cos(car.heading), math.sin(car.heading)
    along = max(0., abs(dx*c + dy*s) - DEFAULT_SPEC.length / 2)
    across = max(0., abs(-dx*s + dy*c) - DEFAULT_SPEC.width / 2)
    return math.hypot(along, across)


def run_and_check(case, seed, weather, closure="detour"):
    city = make_real_city(seed)
    sim = RealDrive(city, weather=weather, closure=closure)
    # Routes are in driving direction; several streets in this network are one-way.
    verified_routes = set()
    minimum_gap = math.inf
    maximum_lane_change = 0.
    seen_states = set()
    updates = []
    initial_route = tuple(sim.route)
    previous_revision = sim.route_version
    deadline = max(600., sim.initial_length / 3.)
    while not sim.finished and sim.time < deadline:
        old = [(c.rear_xy, c.heading, c.speed, c.acceleration) for c in sim.cars]
        t0 = sim.time
        sim.step(DT)
        dt = sim.time - t0
        case.assertAlmostEqual(DT, dt, places=7)
        seen_states.add(sim.state)
        for idx, car in enumerate(sim.cars):
            route = tuple(car.route)
            if route not in verified_routes:
                case.assertTrue(city.legal_route(route), (seed, car.role, route))
                for a, b in zip(route, route[1:]):
                    case.assertIn(b, city.neighbors[a], (seed, t0, idx, a, b))
                verified_routes.add(route)
            # Rear axle travels on the centreline of its own lane. Changing a
            # path object must preserve position, velocity and direction.
            old_r, h0, v0, a0 = old[idx]
            ds = math.dist(car.rear_xy, old_r)
            err = abs(ds - dt*(v0+car.speed)/2)
            maximum_lane_change = max(maximum_lane_change, err)
            case.assertLess(err, .003, (seed, t0, car.role, ds, v0, car.speed))
            case.assertLess(abs(math.remainder(car.heading-h0, 2*math.pi)), .07)
            case.assertGreaterEqual(car.speed, 0.)
            case.assertGreaterEqual((car.speed-v0)/dt, -DEFAULT_SPEC.emergency_brake-.002)
            case.assertLessEqual((car.speed-v0)/dt, DEFAULT_SPEC.max_accel+.002)
            case.assertLessEqual(abs(car.acceleration-a0)/dt, DEFAULT_SPEC.max_jerk+.002)
            a,b = car.route[car.segment:car.segment+2]
            limit = city.speed_limit_mps(a,b)
            if limit is not None:
                case.assertLessEqual(car.speed, limit+.15, (seed, t0, car.role, a,b))
            for walker in sim.walkers:
                if walker.active:
                    gap = person_body_gap(car, walker)
                    minimum_gap = min(minimum_gap, gap)
                    case.assertGreater(gap, .30, (seed, t0, car.role, walker.kind, gap))
        for i, j in combinations(range(len(sim.cars)),2):
            case.assertFalse(overlap(sim.cars[i], sim.cars[j]), (seed, sim.time, i, j))
        for crossing in sim.crossings:
            if crossing.yielded and crossing.phase == 'moving':
                car = sim.ego
                crossing_station = crossing.stations[car]
                case.assertLess(car.station + DEFAULT_SPEC.nose, crossing_station,
                                (seed, sim.time, crossing.kind, car.speed))
        if previous_revision != sim.route_version:
            previous_revision = sim.route_version
            updates.append((sim.time, tuple(sim.route), set(sim.closures), sim.ego.segment))
    case.assertTrue(sim.finished, (seed, weather, sim.time, sim.state))
    case.assertEqual(sim.ego.speed, 0.)
    return sim, initial_route, updates, seen_states, minimum_gap, maximum_lane_change


class RealDriveTests(unittest.TestCase):
    def test_shared_trip_respects_traffic_and_replans(self):
        sim, initial, updates, states, walker_gap, _ = run_and_check(self, 17, 'clear')
        self.assertEqual(sim.state, 'arrived')
        self.assertGreaterEqual(len(sim.cars), 3)
        self.assertEqual(sim.visited[-1], sim.city.goal)
        self.assertTrue(math.isfinite(walker_gap), 'expected people or animals on the trip')
        self.assertTrue(updates, 'expected a real route replacement')
        for _, route, closed, segment in updates:
            self.assertNotEqual(route, initial)
            initial_edges = {edge_key(a,b) for a,b in zip(initial,initial[1:])}
            self.assertTrue(initial_edges & closed)
            self.assertTrue(all(edge_key(a,b) not in closed
                                for a,b in zip(route[segment:], route[segment+1:])))
        by_event = {row['event']: row for row in sim.incident_log}
        for kind in ('pedestrian','animal'):
            detected, cleared = kind+'_detected', kind+'_clear'
            self.assertIn(detected, by_event)
            self.assertIn(cleared, by_event)
            self.assertLess(by_event[detected]['time'],by_event[cleared]['time'])
            self.assertGreater(by_event[detected]['distanceM'], RANGES['fog']/WORLD_PER_METRE)
            self.assertLessEqual(by_event[detected]['distanceM'], RANGES['clear']/WORLD_PER_METRE+.001)
            self.assertGreaterEqual(by_event[kind+'_yield']['time']-by_event[detected]['time'],
                                    REACTION_TIME-.001)
        self.assertIn('rerouted', by_event)

    def test_fog_uses_same_map_and_finishes_its_integrated_trip(self):
        sim, _, updates, _, gap, _ = run_and_check(self, 17, 'fog')
        self.assertEqual(sim.state, 'arrived')
        self.assertTrue(updates)
        self.assertTrue(math.isfinite(gap))
        detects = [r for r in sim.incident_log if r['event'].endswith('_detected')]
        self.assertEqual({r['event'] for r in detects}, {'pedestrian_detected','animal_detected'})
        for row in detects:
            self.assertLessEqual(row['distanceM'], RANGES['fog']/WORLD_PER_METRE+.001)

    def test_parked_lead_clears_goal_and_cross_traffic_releases_junction(self):
        # In the measured network an edge beyond B can be shorter than a car.
        # A car turning away at B and a stopped cross-car must leave a usable berth.
        for seed,weather in ((2,'clear'), (0,'fog')):
            with self.subTest(seed=seed,weather=weather):
                sim, *_ = run_and_check(self, seed, weather)
                self.assertEqual(sim.state, 'arrived')

    def test_no_route_comes_to_rest_and_holds(self):
        sim, *_ = run_and_check(self, 17, 'clear', 'no_route')
        self.assertEqual(sim.state, 'no_route')
        self.assertNotEqual(sim.visited[-1], sim.city.goal)
        self.assertEqual(sim.city.route(sim.route[1], sim.city.goal, sim.closures), [])
        before = (sim.ego.x,sim.ego.y,sim.ego.speed)
        sim.step(1.0)
        self.assertEqual((sim.ego.x,sim.ego.y,sim.ego.speed),before)


if __name__ == '__main__':
    unittest.main()
