"""Behavior checks for the seeded road simulator. Run with Python's unittest."""
import math
import unittest

from route_sim import (
    CAR_HALF_L, CAR_HALF_W, CLEARANCE, CRUISE_SPEED, LATERAL_SPEED, ROAD_HALF,
    Obstacle, Road, Simulation, make_road,
)


TOL = 1e-7


class RoadTests(unittest.TestCase):
    def assert_clear_segment(self, obstacles, start, end):
        """Sweep the padded footprint along a straight segment in (s, d)."""
        s0, d0 = start
        s1, d1 = end
        edge_limit = ROAD_HALF - CAR_HALF_W - CLEARANCE
        self.assertLessEqual(max(abs(d0), abs(d1)), edge_limit + TOL)
        self.assertGreaterEqual(s1, s0)

        for obstacle in obstacles:
            # Restrict the sweep to longitudinal positions where the car and
            # obstacle overlap. Exact contact at the clearance limit is allowed.
            near = max(s0, obstacle.s0 - CAR_HALF_L - CLEARANCE + TOL)
            far = min(s1, obstacle.s1 + CAR_HALF_L + CLEARANCE - TOL)
            if near > far:
                continue
            if s1 > s0:
                slope = (d1 - d0) / (s1 - s0)
                offsets = (d0 + (near - s0) * slope, d0 + (far - s0) * slope)
            else:
                offsets = (d0, d1)
            left_is_clear = max(offsets) + CAR_HALF_W + CLEARANCE <= obstacle.left + TOL
            right_is_clear = min(offsets) - CAR_HALF_W - CLEARANCE >= obstacle.right - TOL
            self.assertTrue(left_is_clear or right_is_clear, (start, end, obstacle))

    def drive(self, road, dt=0.1):
        sim = Simulation(road)
        checked_path = None

        # Allow time for acceleration and braking beyond cruising the road.
        budget = math.ceil((2 * road.length / CRUISE_SPEED + 30) / dt)
        for _ in range(budget):
            if sim.path is not checked_path:
                for start, end in zip(sim.path, sim.path[1:]):
                    self.assert_clear_segment(sim.seen_obstacles, start, end)
                checked_path = sim.path
            old_s, old_d = sim.s, sim.d
            sim.step(dt)
            self.assertGreaterEqual(sim.s, old_s - TOL)
            self.assertLessEqual(sim.s - old_s, CRUISE_SPEED * dt + TOL)
            self.assertLessEqual(abs(sim.d - old_d), LATERAL_SPEED * dt + TOL)
            # A tick can cross a waypoint, where the slope changes. Split the
            # actual traveled interval there instead of cutting that corner.
            trace = [(old_s, old_d)]
            if sim.path is checked_path:
                trace.extend(pt for pt in sim.path if old_s < pt[0] < sim.s)
            else:
                switch = sim.path[0][0]
                trace.extend(pt for pt in checked_path if old_s < pt[0] < min(switch, sim.s))
                trace.extend(pt for pt in sim.path if old_s < pt[0] < sim.s)
            trace.append((sim.s, sim.d))
            for start, end in zip(trace, trace[1:]):
                self.assert_clear_segment(road.obstacles, start, end)
            if sim.status in ("stopped", "finished"):
                self.assertAlmostEqual(sim.speed, 0)
                if sim.status == "finished":
                    self.assertAlmostEqual(sim.s, road.length)
                return sim
        self.fail(f"No terminal state on seed {road.seed} after {budget} steps")

    def test_seed_replays_road_shape_and_obstacles(self):
        a = make_road(37, "mixed")
        b = make_road(37, "mixed")
        c = make_road(38, "mixed")

        def geometry(road):
            return tuple(road.center(s) for s in range(0, int(road.length), 73))

        def objects(road):
            return tuple((o.s0, o.s1, o.left, o.right, o.source) for o in road.obstacles)

        self.assertEqual((a.length, geometry(a), objects(a)), (b.length, geometry(b), objects(b)))
        self.assertNotEqual(geometry(a), geometry(c))
        self.assertNotEqual(objects(a), objects(c))
        self.assertEqual({o.source for o in a.obstacles}, {"fixed", "random"})

    def test_clear_road_and_alternating_left_and_right_detours(self):
        self.assertEqual(self.drive(make_road(4, "clear")).status, "finished")
        # The first obstacle only admits a passage on the right. The second
        # only admits a passage on the left, requiring an actual side change.
        road = Road(4, 1100, (
            Obstacle(300, 350, -ROAD_HALF, 15),
            Obstacle(700, 750, -15, ROAD_HALF),
        ))
        sim = self.drive(road)
        self.assertEqual((sim.status, sim.passed), ("finished", 2))

    def test_gap_width_includes_both_safety_margins(self):
        required = 2 * (CAR_HALF_W + CLEARANCE)
        for gap, expected in ((required - 2, "stopped"), (required, "finished"),
                              (required + 2, "finished")):
            with self.subTest(gap=gap):
                # The only opening is away from the original centerline.
                gap_center = 29
                road = Road(8, 800, (
                    Obstacle(320, 370, -ROAD_HALF, gap_center - gap / 2),
                    Obstacle(320, 370, gap_center + gap / 2, ROAD_HALF),
                ))
                sim = self.drive(road)
                self.assertEqual(sim.status, expected)

    def test_two_staggered_partial_obstacles_can_block_the_road(self):
        road = Road(6, 850, (
            Obstacle(300, 365, -ROAD_HALF, 10),
            Obstacle(330, 390, 0, ROAD_HALF),
        ))
        sim = self.drive(road)
        self.assertEqual(sim.status, "stopped")
        self.assertLessEqual(sim.s + CAR_HALF_L + CLEARANCE, 330 + TOL)

    def test_new_sighting_preserves_a_reachable_lane_change(self):
        # At s=257 the newly visible fourth obstacle triggers replanning
        # while the car is still passing the first three on the right.
        road = Road(1, 1550, (
            Obstacle(179, 282, -1, 38),
            Obstacle(261, 344, -99, -7),
            Obstacle(304, 390, 55, 70),
            Obstacle(657, 686, -4, 20),
        ))
        sim = self.drive(road, dt=0.13)
        self.assertEqual((sim.status, sim.passed), ("finished", 4))

    def test_full_blockage_stops_with_front_clear_and_stays_stopped(self):
        wall = Obstacle(410, 450, -ROAD_HALF, ROAD_HALF)
        road = Road(12, 1000, (wall,))
        for dt in (1 / 60, 0.27):
            with self.subTest(dt=dt):
                sim = self.drive(road, dt)
                self.assertEqual((sim.status, sim.passed), ("stopped", 0))
                self.assertAlmostEqual(sim.speed, 0)
                self.assertAlmostEqual(sim.s + CAR_HALF_L + CLEARANCE, wall.s0)
                position = sim.s, sim.d
                for _ in range(10):
                    sim.step(dt)
                self.assertEqual((sim.s, sim.d, sim.speed, sim.status), (*position, 0, "stopped"))

    def test_wall_beyond_initial_sight_is_seen_and_braked_for(self):
        wall = Obstacle(1050, 1100, -ROAD_HALF, ROAD_HALF)
        sim = Simulation(Road(3, 1500, (wall,)))
        self.assertNotIn(wall, sim.seen_obstacles)
        first_seen = None
        moving_while_braking = False
        for _ in range(2400):
            old_speed = sim.speed
            sim.step(1 / 60)
            if first_seen is None and wall in sim.seen_obstacles:
                first_seen = sim.s
            if 0 < sim.speed < old_speed - TOL:
                self.assertIn(wall, sim.seen_obstacles)
                self.assertLess(sim.s + CAR_HALF_L + CLEARANCE, wall.s0)
                moving_while_braking = True
            if sim.status == "stopped":
                break
        self.assertIsNotNone(first_seen)
        self.assertGreater(first_seen, 0)
        self.assertTrue(moving_while_braking)
        self.assertEqual(sim.status, "stopped")
        self.assertAlmostEqual(sim.s + CAR_HALF_L + CLEARANCE, wall.s0)

    def test_seeded_scenarios_stay_clear_until_their_terminal_state(self):
        for seed in (0, 2, 7, 11, 19, 37):
            for scenario in ("pass", "blocked", "mixed", "random"):
                with self.subTest(seed=seed, scenario=scenario):
                    road = make_road(seed, scenario)
                    sim = self.drive(road)
                    if scenario == "pass":
                        self.assertEqual(sim.status, "finished")
                        self.assertEqual(sim.passed, len(road.obstacles))
                    elif scenario == "blocked":
                        self.assertEqual(sim.status, "stopped")
                    elif scenario == "mixed":
                        self.assertGreaterEqual(sim.passed, 1)

    def test_mixed_roads_can_finish_or_stop_at_different_points(self):
        finishes = 0
        stops_before_other_obstacles = set()
        stops_at_last_obstacle = set()
        for seed in range(32):
            with self.subTest(seed=seed):
                road = make_road(seed, "mixed")
                sim = self.drive(road)
                walls = [o for o in road.obstacles if o.left == -ROAD_HALF and o.right == ROAD_HALF]
                if not walls:
                    self.assertEqual((sim.status, sim.passed), ("finished", len(road.obstacles)))
                    finishes += 1
                    continue
                self.assertEqual(len(walls), 1)
                wall = walls[0]
                self.assertEqual(wall.source, "random")
                self.assertEqual(sim.status, "stopped")
                self.assertAlmostEqual(sim.s + CAR_HALF_L + CLEARANCE, wall.s0)
                self.assertGreaterEqual(sim.passed, 2)
                if any(o.s0 > wall.s0 for o in road.obstacles):
                    stops_before_other_obstacles.add(wall.s0)
                else:
                    stops_at_last_obstacle.add(wall.s0)
        self.assertGreater(finishes, 0)
        self.assertGreater(len(stops_before_other_obstacles), 1)
        self.assertTrue(stops_at_last_obstacle)


if __name__ == "__main__":
    unittest.main()
