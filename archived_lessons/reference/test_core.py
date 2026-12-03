"""Geometry and safety regression checks for the explained teaching demo.

Run: python3 -m unittest discover -s tests -v
Uses SDL's dummy video/audio drivers; no desktop window is needed.
"""
import math
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import main as demo


class GeometryTests(unittest.TestCase):
    def test_forward_motion_uses_screen_coordinates(self):
        car = demo.Car(x=10, y=20, heading=90, speed=2)
        car.move(0, turn_rate=4)
        self.assertAlmostEqual(car.x, 10)
        self.assertAlmostEqual(car.y, 22)
        car.heading = 0
        car.move(0, turn_rate=4)
        self.assertAlmostEqual(car.x, 12)
        self.assertAlmostEqual(car.y, 22)

    def test_large_command_cannot_turn_faster_than_full_lock(self):
        car = demo.Car(x=10, y=20, heading=0, speed=2)
        car.move(6, turn_rate=4)
        self.assertAlmostEqual(car.heading, 4)
        self.assertAlmostEqual(car.x, 10 + 2 * math.cos(math.radians(4)))
        self.assertAlmostEqual(car.y, 20 + 2 * math.sin(math.radians(4)))

    def test_sensor_fan_rotates_with_the_car(self):
        car = demo.Car(x=100, y=100, heading=90, speed=2)
        left, right = demo.sensor_points(car, [-30, 30], 25)
        self.assertGreater(left[0], car.x)
        self.assertLess(right[0], car.x)
        for point in (left, right):
            self.assertGreater(point[1], car.y)
            self.assertAlmostEqual(math.hypot(point[0] - car.x, point[1] - car.y), 25)

    def test_negative_float_coordinates_do_not_round_into_the_track(self):
        track = demo.make_track()
        track.fill((40, 40, 40))
        self.assertTrue(demo.on_line(track, 0, 0))
        self.assertFalse(demo.on_line(track, -0.5, 0))
        self.assertFalse(demo.on_line(track, 0, -0.5))
        self.assertFalse(demo.on_line(track, track.get_width(), 0))
        self.assertFalse(demo.on_line(track, 0, track.get_height()))

    def test_dark_means_smaller_rgb_sum(self):
        track = demo.make_track()
        self.assertTrue(demo.on_line(track, 450, 115))
        self.assertFalse(demo.on_line(track, 0, 0))
        track.set_at((0, 0), (100, 100, 100))
        self.assertFalse(demo.on_line(track, 0, 0), "Threshold is strict sum < 300")


class ControllerTests(unittest.TestCase):
    def test_bang_bang_direction_and_missing_line_memory(self):
        cases = [([True, True], 0), ([True, False], -1), ([False, True], 1)]
        for readings, expected in cases:
            with self.subTest(readings=readings):
                self.assertEqual(demo.brain(readings, 0.5, "bang", [-30, 30], 0.03), expected)
        self.assertEqual(demo.brain([False, False], -1, "bang", [-30, 30], 0.03), -1)

    def test_proportional_command_uses_mean_seen_angle(self):
        angles = [-40, -20, 0, 20, 40]
        self.assertAlmostEqual(demo.brain([False, False, False, True, True], 0, "p", angles, 0.03), 0.9)
        self.assertEqual(demo.brain([True, False, False, False, True], 1, "p", angles, 0.03), 0)
        self.assertEqual(demo.brain([False] * 5, 0.75, "p", angles, 0.03), 0.75)

    def test_raw_p_command_is_retained_for_the_assignment_metric(self):
        command = demo.brain([True, False, False, False, False], 0, "p", [-40, -20, 0, 20, 40], 0.15)
        self.assertEqual(command, -6)
        car = demo.Car(x=10, y=20, heading=90, speed=2)
        car.move(command, turn_rate=4)
        self.assertAlmostEqual(car.heading, 86)


class SafetyTests(unittest.TestCase):
    def make_sim(self, **overrides):
        values = dict(mode="p", kp=0.03, speed=2, turn_rate=4, distance=25)
        values.update(overrides)
        return demo.Simulator(demo.Config(**values))

    def test_stop_is_on_the_thirtieth_autonomous_missing_sample(self):
        sim = self.make_sim()
        sim.set_autopilot(True)
        with patch.object(demo, "read_sensors", return_value=[False] * 5):
            for _ in range(29):
                sim.step()
            self.assertFalse(sim.stopped)
            self.assertEqual(sim.lost_frames, 29)
            old_position = (sim.car.x, sim.car.y, sim.car.heading)
            sim.step()
            self.assertTrue(sim.stopped)
            self.assertEqual(sim.car.speed, 0)
            self.assertEqual((sim.car.x, sim.car.y, sim.car.heading), old_position)

    def test_a_good_sample_breaks_the_consecutive_loss_streak(self):
        sim = self.make_sim()
        sim.set_autopilot(True)
        with patch.object(demo, "read_sensors", return_value=[False] * 5):
            for _ in range(29):
                sim.step()
        with patch.object(demo, "read_sensors", return_value=[False, False, True, False, False]):
            sim.step()
        self.assertEqual(sim.lost_frames, 0)
        with patch.object(demo, "read_sensors", return_value=[False] * 5):
            for _ in range(29):
                sim.step()
            self.assertFalse(sim.stopped)
            sim.step()
        self.assertTrue(sim.stopped)

    def test_manual_sensor_loss_does_not_prearm_the_stop(self):
        sim = self.make_sim()
        with patch.object(demo, "read_sensors", return_value=[False] * 5):
            for _ in range(50):
                sim.step()
            self.assertEqual(sim.lost_frames, 0)
            self.assertFalse(sim.stopped)
            sim.set_autopilot(True)
            for _ in range(29):
                sim.step()
            self.assertFalse(sim.stopped)
            sim.step()
        self.assertTrue(sim.stopped)

    def test_latched_stop_cannot_be_released_by_a_speed_change(self):
        sim = self.make_sim()
        sim.set_autopilot(True)
        with patch.object(demo, "read_sensors", return_value=[False] * 5):
            for _ in range(30):
                sim.step()
        old_position = (sim.car.x, sim.car.y, sim.car.heading)
        sim.car.speed = 9
        with patch.object(demo, "read_sensors", return_value=[True] * 5):
            sim.step(manual_steer=1)
        self.assertTrue(sim.stopped)
        self.assertEqual(sim.car.speed, 0)
        self.assertEqual((sim.car.x, sim.car.y, sim.car.heading), old_position)
        sim.reset()
        self.assertFalse(sim.stopped)
        self.assertEqual(sim.car.speed, 2)

    def test_reset_removes_previous_trial_measurements(self):
        sim = self.make_sim(speed=4)
        sim.frames_off_line = 40
        sim.frames = 100
        sim.wobble = 2.5
        sim.prev_steer = 1
        sim.last_steer = 1
        sim.lost_frames = 15
        sim.laps = 2
        sim.lap_times.append(20.0)
        sim.car.x = 200
        sim.car.speed = 8
        sim.reset()
        for field in ("frames_off_line", "frames", "wobble", "prev_steer", "last_steer", "lost_frames", "laps"):
            self.assertEqual(getattr(sim, field), 0, field)
        self.assertEqual(sim.lap_times, [])
        self.assertEqual(sim.car.speed, 4)
        self.assertEqual((sim.car.x, sim.car.y), (450, 115))

    def test_lap_requires_ordered_gates_and_a_real_finish_crossing(self):
        sim = self.make_sim()

        def visit(x, y):
            # Simulate the previous/new x pair used by the frame update.
            sim.previous_x = sim.car.x
            sim.car.x, sim.car.y = x, y
            sim.frames += 1
            sim._count_lap()

        # Starting-line oscillation and out-of-order checkpoints are not laps.
        for point in [(449, 115), (451, 115), (450, 485), (120, 300), (451, 115)]:
            visit(*point)
        self.assertEqual(sim.laps, 0)
        self.assertEqual(sim.next_gate, 0)

        # Right, bottom and left arm the finish, but entering the top sector
        # to the LEFT of the finish does not yet complete a whole lap.
        for point in [(780, 300), (450, 485), (120, 300), (410, 115), (449, 115)]:
            visit(*point)
        self.assertEqual(sim.next_gate, 3)
        self.assertEqual(sim.laps, 0)
        visit(451, 115)
        self.assertEqual(sim.laps, 1)
        self.assertEqual(len(sim.lap_times), 1)
        self.assertEqual(sim.next_gate, 0)
        visit(449, 115)
        visit(451, 115)
        self.assertEqual(sim.laps, 1)

    def test_stationary_car_at_start_does_not_create_laps(self):
        sim = self.make_sim(speed=0)
        for _ in range(500):
            sim.step()
        self.assertEqual(sim.laps, 0)
        self.assertEqual(sim.lap_times, [])


if __name__ == "__main__":
    unittest.main()
