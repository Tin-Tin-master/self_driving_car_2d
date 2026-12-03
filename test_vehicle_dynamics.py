"""Analytical and two-vehicle regressions for the SI vehicle model."""
import math
import unittest
from dataclasses import replace

from vehicle_dynamics import (DEFAULT_SPEC, GRAVITY, VehicleState, advance_vehicle,
                              curve_speed_limit, steer_for_curvature, stopping_distance)


class VehicleDynamicsTests(unittest.TestCase):
    dt = 1/30

    def assert_jerk(self, previous, current):
        self.assertLessEqual(abs(current.a - previous.a), DEFAULT_SPEC.max_jerk * self.dt + 1e-9)
        self.assertGreaterEqual(current.v, 0.0)
        self.assertGreaterEqual(current.s, previous.s - 1e-9)

    def test_launch_integrates_constant_jerk_exactly(self):
        result = advance_vehicle(VehicleState(), .1, desired_speed=12)
        jerk = DEFAULT_SPEC.max_jerk
        self.assertAlmostEqual(result.a, jerk * .1)
        self.assertAlmostEqual(result.v, jerk * .1**2/2)
        self.assertAlmostEqual(result.s, jerk * .1**3/6)

    def test_braking_distance_matches_both_analytical_profiles(self):
        j, b = DEFAULT_SPEC.max_jerk, DEFAULT_SPEC.service_brake
        # Symmetric braking from zero initial acceleration: mean speed is v/2.
        for v in (.6, 1., 4., 10., 16.):
            duration = 2*math.sqrt(v/j) if v*j < b*b else v/b + b/j
            self.assertAlmostEqual(stopping_distance(v), v*duration/2, places=9)

    def test_stops_at_destination_and_can_leave_again(self):
        for initial, line in [(VehicleState(), 55), (VehicleState(7, 10), 42)]:
            car = initial
            for tick in range(600):
                next_car = advance_vehicle(car, self.dt, desired_speed=12,
                                           stop_distance=line-car.s)
                self.assert_jerk(car, next_car)
                self.assertGreaterEqual(next_car.a, -DEFAULT_SPEC.service_brake - 1e-8)
                car = next_car
                if tick > 5 and car.v == 0:
                    break
            self.assertEqual((car.v, car.a), (0., 0.))
            self.assertAlmostEqual(car.s, line, places=6)
            self.assertEqual(advance_vehicle(car, self.dt, desired_speed=12, stop_distance=0), car)
            self.assertGreater(advance_vehicle(car, self.dt, desired_speed=12).v, 0)

    def test_impossible_one_metre_stop_has_no_snap(self):
        previous = VehicleState(v=10)
        seen = []
        for _ in range(200):
            car = advance_vehicle(previous, self.dt, desired_speed=10, stop_distance=1-previous.s)
            self.assert_jerk(previous, car)
            self.assertGreaterEqual(car.a, -DEFAULT_SPEC.emergency_brake - 1e-8)
            seen.append(car)
            if car.v == 0:
                break
            previous = car
        self.assertGreater(seen[0].v, 9.9)
        self.assertEqual(seen[-1].v, 0)
        self.assertGreater(seen[-1].s, 100/(2*DEFAULT_SPEC.emergency_brake))

    def test_two_car_queue_stops_and_restarts_with_measured_gap(self):
        follower, leader = VehicleState(), VehicleState(21, 6)
        smallest = math.inf
        for tick in range(1500):
            gap = leader.s - follower.s - DEFAULT_SPEC.length
            next_follower = advance_vehicle(follower, self.dt, desired_speed=12,
                                            lead_gap=gap, lead_speed=leader.v)
            next_leader = advance_vehicle(leader, self.dt, desired_speed=9,
                                          stop_distance=100-leader.s if tick < 1000 else None)
            self.assert_jerk(follower, next_follower)
            smallest = min(smallest, gap)
            leader, follower = next_leader, next_follower
            if tick == 900:
                self.assertEqual((leader.v, follower.v), (0., 0.))
                self.assertAlmostEqual(gap, DEFAULT_SPEC.standstill_gap, places=6)
        self.assertGreaterEqual(smallest, DEFAULT_SPEC.standstill_gap - 1e-7)
        self.assertAlmostEqual(follower.v, 9., delta=.12)

    def test_turn_preview_reduces_speed_before_apex(self):
        def curvature(s):
            return math.sin(math.pi*(s-40)/30)/5 if 40 < s < 70 else 0.0

        car = VehicleState()
        largest = 0.0
        for _ in range(1500):
            bend = curvature(car.s)
            largest = max(largest, car.v**2 * abs(bend))
            hints = ((d, curvature(car.s+d)) for d in range(1, 46))
            car = advance_vehicle(car, self.dt, desired_speed=12, curvature=bend,
                                  upcoming_curves=hints)
            if car.s > 105:
                break
        self.assertGreater(car.s, 105)
        self.assertLess(largest, 1.02 * DEFAULT_SPEC.max_lateral)
        self.assertAlmostEqual(math.tan(steer_for_curvature(-.16)) / DEFAULT_SPEC.wheelbase,
                               -.16)
        self.assertAlmostEqual(curve_speed_limit(-.16)**2*.16, DEFAULT_SPEC.max_lateral)

    def test_combined_grip_caps_acceleration(self):
        spec = replace(DEFAULT_SPEC, friction=.45, max_lateral=6.0, max_accel=10.)
        v, bend = 7., .086
        car = VehicleState(v=v)
        # Under a demand to slow, lateral force uses most of the grip.
        for _ in range(15):
            car = advance_vehicle(car, self.dt, desired_speed=2, curvature=bend, spec=spec)
            self.assertLessEqual(math.hypot(car.a, car.v**2*bend), spec.friction*GRAVITY + 1e-7)


if __name__ == "__main__":
    unittest.main()
