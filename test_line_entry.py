"""Headless regression tests for the project's oval, nominal speed 2 px/frame."""
import unittest

from main import START, Car, brain, make_track, on_line, read_sensors


class LineEntryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.track = make_track()

    def advance(self, car, previous=0.0):
        readings = read_sensors(car, self.track)
        steer = brain(readings, previous)
        return car.line_entry.drive(car, self.track, readings, steer, True, on_line)

    def run_laps(self, start, must_join):
        car = Car(*start)
        car.speed = 2.0
        previous = 0.0
        laps = gate = off_line = 0
        tracking = not must_join
        crossed_start = not must_join
        entered_turn = False
        for frame in range(1, 6501):
            old_x = car.x
            previous = self.advance(car, previous)
            mode = car.line_entry.mode
            self.assertNotEqual(mode, "stopped", (start, frame))
            entered_turn |= mode == "turn"
            if must_join and entered_turn and mode == "follow":
                tracking = True
            if not tracking:
                continue
            off_line += not on_line(self.track, car.x, car.y)
            finish = old_x < START[0] <= car.x and car.y < 180
            if not crossed_start:
                crossed_start = finish
                continue
            gates = (car.x > 700, car.y > 450, car.x < 200, finish)
            if gates[gate]:
                gate += 1
                if gate == 4:
                    laps += 1
                    gate = 0
                    if laps == 3:
                        break
        self.assertEqual((entered_turn, laps, off_line), (must_join, 3, 0), start)
        print(f"{start}: laps={laps} tracking_off_line={off_line} frames={frame}")

    def test_original_start(self):
        self.run_laps(START, must_join=False)

    def test_perpendicular_entry_at_right_edge(self):
        self.run_laps((740, 300, 0), must_join=True)

    def test_perpendicular_entry_at_top_edge(self):
        self.run_laps((450, 170, -90), must_join=True)

    def test_perpendicular_entry_at_left_edge(self):
        self.run_laps((160, 300, 180), must_join=True)

    def test_perpendicular_entry_at_bottom_edge(self):
        self.run_laps((450, 430, 90), must_join=True)

    def check_oblique_entry(self, angle):
        car = Car(740, 300, angle)
        car.speed = 2.0
        steer = 0.0
        for _ in range(120):
            steer = self.advance(car, steer)
            if on_line(self.track, car.x, car.y):
                break
        else:
            self.fail(f"{angle:+}°: car did not reach the line within 120 frames")

        reached_left_side = False
        for frame in range(1, 601):
            steer = self.advance(car, steer)
            self.assertTrue(on_line(self.track, car.x, car.y),
                            f"{angle:+}°: left the line {frame} frames after entry")
            if car.x < 200:
                reached_left_side = True
        self.assertTrue(reached_left_side, f"{angle:+}°: never reached the left side")
        self.assertEqual(car.line_entry.mode, "follow")

    def test_positive_45_degree_entry(self):
        self.check_oblique_entry(45)

    def test_negative_45_degree_entry(self):
        self.check_oblique_entry(-45)

    def test_stops_on_30th_sample_and_stays_stopped(self):
        car = Car(450, 300, 0)
        for _ in range(29):
            self.advance(car)
        self.assertNotEqual(car.line_entry.mode, "stopped")
        position = (car.x, car.y, car.heading)
        self.advance(car)
        self.assertEqual(car.line_entry.mode, "stopped")
        self.assertEqual((car.x, car.y, car.heading), position)
        car.speed = 3.0
        car.line_entry.drive(car, self.track, [True, True], 1.0, False, on_line)
        self.assertEqual((car.x, car.y, car.heading), position)
        self.assertEqual(car.speed, 0.0)
        print("center: stopped on autonomous sample 30")

    def test_good_sample_or_manual_mode_breaks_the_loss_streak(self):
        for found_line in (True, False):
            car = Car(450, 300, 0)
            guard = car.line_entry
            for _ in range(29):
                guard.drive(car, self.track, [False, False], 0.0, True, on_line)
            guard.drive(car, self.track, [found_line, False], 0.0, found_line, on_line)
            guard.drive(car, self.track, [False, False], 0.0, True, on_line)
            self.assertEqual((guard.mode, guard.lost_frames), ("follow", 1))


if __name__ == "__main__":
    unittest.main()
