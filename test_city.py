"""Regression checks for the city generator and the A-to-B driving simulation."""
import math
import unittest

from city_map import edge_key, make_city
from city_sim import CRUISE, CitySim, FIXED_DT


def streets(path):
    return [edge_key(a, b) for a, b in zip(path, path[1:])]


def route_length(city, path):
    return sum(city.distance(a, b) for a, b in zip(path, path[1:]))


def car_bodies_overlap(ego, other):
    # Use the full oriented bounds of the car body, including the nose and tail.
    dx, dy = other.x - ego.x, other.y - ego.y
    if dx * dx + dy * dy > 4 * (7 ** 2 + 4 ** 2):
        return False
    axes = []
    for heading in (ego.heading, other.heading):
        forward = math.cos(heading), math.sin(heading)
        axes.extend((forward, (-forward[1], forward[0])))
    half_extents = (7, 4, 7, 4)
    for nx, ny in axes:
        separation = abs(dx * nx + dy * ny)
        combined = sum(extent * abs(wx * nx + wy * ny)
                       for extent, (wx, wy) in zip(half_extents, axes))
        if separation >= combined:
            return False
    return True


class CityMapTests(unittest.TestCase):
    def test_same_seed_reproduces_geometry_signals_and_destination(self):
        first = make_city(42)
        replay = make_city(42)
        for attribute in ("nodes", "edges", "lots", "lights", "start", "goal"):
            with self.subTest(attribute=attribute):
                self.assertEqual(getattr(first, attribute), getattr(replay, attribute))
        self.assertEqual(first.route(first.start, first.goal), replay.route(replay.start, replay.goal))

    def test_seeds_change_roads_endpoints_and_trip_lengths(self):
        endpoints, road_counts, lengths = set(), set(), set()
        for seed in range(16):
            city = make_city(seed)
            path = city.route(city.start, city.goal)
            self.assertNotEqual(city.start, city.goal)
            self.assertEqual((path[0], path[-1]), (city.start, city.goal))
            self.assertEqual(len(path), len(set(path)))
            self.assertTrue(set(streets(path)) <= city.edges)
            self.assertTrue(set(path[1:-1]) & city.lights)
            self.assertGreaterEqual(route_length(city, path) + 1e-7,
                                    math.dist(city.nodes[city.start], city.nodes[city.goal]))
            endpoints.add((city.nodes[city.start], city.nodes[city.goal]))
            road_counts.add(len(city.edges))
            lengths.add(round(route_length(city, path)))
        self.assertGreater(len(endpoints), 1)
        self.assertGreater(len(road_counts), 1)
        self.assertGreater(len(lengths), 1)

    def test_closed_street_is_avoided_and_an_isolated_goal_has_no_route(self):
        city = make_city(42)
        original = city.route(city.start, city.goal)
        path_edges = streets(original)
        closed = path_edges[len(path_edges) // 2]
        alternate = city.route(city.start, city.goal, {closed})
        self.assertEqual((alternate[0], alternate[-1]), (city.start, city.goal))
        self.assertNotIn(closed, streets(alternate))
        self.assertTrue(set(streets(alternate)) <= city.edges)
        self.assertGreaterEqual(route_length(city, alternate) + 1e-7,
                                route_length(city, original))
        sealed = {edge for edge in city.edges if city.goal in edge}
        self.assertEqual(city.route(city.start, city.goal, sealed), [])


class CityDrivingTests(unittest.TestCase):
    def ticks(self, sim):
        # This bound also detects a driver that never resumes after yielding.
        for _ in range(round(240 / FIXED_DT)):
            if sim.finished:
                break
            sim.step(FIXED_DT)
            yield sim
        self.assertTrue(sim.finished, (sim.city.seed, sim.state, sim.path))

    def assert_arrived(self, sim):
        self.assertEqual(sim.state, "arrived")
        self.assertEqual(sim.visited[-1], sim.city.goal)
        self.assertAlmostEqual(sim.speed, 0.0)
        self.assertAlmostEqual(sim.remaining, 0.0)

    def test_same_city_replays_the_same_trip(self):
        first = CitySim(make_city(42), "mixed")
        replay = CitySim(make_city(42), "mixed")
        for tick in self.ticks(first):
            replay.step(FIXED_DT)
            self.assertEqual((tick.state, tick.x, tick.y, tick.speed),
                             (replay.state, replay.x, replay.y, replay.speed))
        self.assertEqual(first.events, replay.events)
        self.assertEqual(first.visited, replay.visited)
        self.assert_arrived(replay)

    def test_mixed_trips_have_different_numbers_of_actors_and_events(self):
        populations, encounters = set(), set()
        for seed in range(8):
            sim = CitySim(make_city(seed), "mixed")
            populations.add(len(sim.actors))
            for _ in self.ticks(sim):
                pass
            encounters.add(sim.encounters)
            self.assert_arrived(sim)
        self.assertGreater(len(populations), 1)
        self.assertGreater(len(encounters), 1)

    def test_no_two_approaches_have_green_at_the_same_time(self):
        sim = CitySim(make_city(2), "clear")
        lit = next(iter(sim.city.lights))
        phases = set()
        for _ in range(round(60 / FIXED_DT)):
            across = sim.light_state(lit, horizontal=True)
            along = sim.light_state(lit, horizontal=False)
            self.assertFalse(across == along == "green")
            phases.add(across)
            sim.step(FIXED_DT)
        self.assertTrue({"green", "amber", "red"} <= phases)

    def test_collapsed_street_is_avoided_and_other_streets_reach_b(self):
        sim = CitySim(make_city(42), "collapse")
        previous = sim.city.start
        previous_xy = sim.x, sim.y
        for tick in self.ticks(sim):
            here = tick.x, tick.y
            self.assertLessEqual(math.dist(previous_xy, here), CRUISE * FIXED_DT + 1e-7)
            previous_xy = here
            last = tick.visited[-1]
            if previous != last:
                self.assertNotIn(edge_key(previous, last), tick.blocked)
                previous = last
        self.assertTrue(sim.blocked)
        self.assertGreaterEqual(sim.reroutes, 1)
        self.assert_arrived(sim)

    def test_stops_when_all_roads_to_b_are_closed(self):
        sim = CitySim(make_city(42), "clear")
        for a, b in sim.city.edges:
            if sim.city.goal in (a, b):
                sim.close_street(a, b)
        for _ in self.ticks(sim):
            pass
        self.assertEqual(sim.state, "no_route")
        self.assertEqual(sim.speed, 0.0)
        self.assertNotEqual(sim.visited[-1], sim.city.goal)
        position = (sim.x, sim.y)
        for _ in range(30):
            sim.step(FIXED_DT)
        self.assertEqual((sim.x, sim.y), position)

    def test_driver_yields_to_vehicles_people_and_animals_then_continues(self):
        for scenario, kind in (("traffic", "car"), ("pedestrian", "pedestrian"), ("animal", "animal")):
            with self.subTest(scenario=scenario):
                sim = CitySim(make_city(42), scenario)
                did_stop = resumed = False
                nearby_positions = set()
                for tick in self.ticks(sim):
                    if tick.state == scenario:
                        for actor in tick.actors:
                            if actor.active and actor.kind == kind:
                                gap = math.hypot(tick.x - actor.x, tick.y - actor.y)
                                if gap < 60:
                                    self.assertGreater(gap, 5.0)
                                    nearby_positions.add((round(actor.x, 2), round(actor.y, 2)))
                        if tick.speed < 1e-7:
                            did_stop = True
                    elif did_stop and tick.speed > 1:
                        resumed = True
                self.assertGreater(len(nearby_positions), 1, "Missing moving road user near the car")
                self.assertTrue(did_stop, "No stop before crossing")
                self.assertTrue(resumed, "Did not resume after the crossing cleared")
                self.assert_arrived(sim)

    def test_cars_yield_with_room_for_a_turn_into_their_street(self):
        cases = ((14, "traffic"), (2, "mixed"), (3, "collapse"),
                 (229905, "mixed"), (794617, "traffic"))
        for seed, scenario in cases:
            with self.subTest(seed=seed, scenario=scenario):
                sim = CitySim(make_city(seed), scenario)
                for tick in self.ticks(sim):
                    for actor in tick.actors:
                        if actor.active and actor.kind == "car":
                            self.assertFalse(car_bodies_overlap(tick, actor),
                                             f"Vehicles overlapped at {tick.time:.2f}s")
                self.assert_arrived(sim)

    def test_crossing_car_waits_at_red_and_enters_on_green(self):
        sim = CitySim(make_city(14), "traffic")
        waiting = committed = False
        previous_xy = None
        for tick in self.ticks(sim):
            for actor in tick.actors:
                if not actor.active or actor.junction is None:
                    continue
                phase = sim.light_state(actor.junction, actor.horizontal)
                if not actor.committed and phase == "red":
                    waiting |= previous_xy == (actor.x, actor.y)
                if actor.committed and not committed:
                    self.assertEqual(phase, "green")
                    committed = True
                previous_xy = actor.x, actor.y
        self.assertTrue(waiting)
        self.assertTrue(committed)
        self.assert_arrived(sim)

    def test_signalled_approach_stops_and_resumes(self):
        sim = CitySim(make_city(42), "clear")
        stopped = resumed = False
        for tick in self.ticks(sim):
            if tick.state == "signal" and tick.speed < 1e-7:
                self.assertGreaterEqual(len(tick.path), 2)
                source, target = (sim.city.nodes[n] for n in tick.path[:2])
                horizontal = abs(target[0] - source[0]) > abs(target[1] - source[1])
                self.assertIn(tick.path[1], sim.city.lights)
                self.assertIn(sim.light_state(tick.path[1], horizontal), {"red", "amber"})
                stopped = True
            elif stopped and tick.speed > 1:
                resumed = True
        self.assertTrue(stopped and resumed)
        self.assert_arrived(sim)


if __name__ == "__main__":
    unittest.main()
