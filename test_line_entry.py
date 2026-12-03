"""Headless regression tests for the project's oval."""
import math
import unittest

from main import START, Car, brain, make_track, on_line, read_sensors, sensor_points


class LineEntryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.track = make_track()

    def advance(self, car, previous=0.0):
        readings = read_sensors(car, self.track)
        steer = brain(readings, previous)
        return car.line_entry.drive(car, self.track, readings, steer, True, on_line)

    def test_isolated_spot_does_not_override_the_other_probe_on_the_track(self):
        for y, spot_probe, expected in ((100, 0, [False, True]), (130, 1, [True, False])):
            with self.subTest(spot_probe=spot_probe):
                track = self.track.copy()
                car = Car(450, y, 0)
                self.assertEqual(read_sensors(car, track), expected)
                points = sensor_points(car)
                x, y_pixel = map(int, points[spot_probe])
                stripe_color = track.get_at(tuple(map(int, points[1 - spot_probe])))
                track.fill(stripe_color, (x - 3, y_pixel - 3, 7, 7))
                self.assertTrue(on_line(track, x, y_pixel))
                self.assertEqual(read_sensors(car, track), expected)

    def test_sensor_requires_dark_center_and_accepts_one_axial_neighbor(self):
        car = Car(450, 300, 0)
        x, y = map(int, sensor_points(car)[0])
        for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            with self.subTest(dx=dx, dy=dy):
                track = self.track.copy()
                # A short strip extends in one direction, leaving the center clear.
                for step in range(1, 9):
                    track.set_at((x + step * dx, y + step * dy), (40, 40, 40))
                self.assertEqual(read_sensors(car, track), [False, False])
                track.set_at((x, y), (40, 40, 40))
                self.assertEqual(read_sensors(car, track), [True, False])

    def test_square_spot_is_rejected_at_its_center_edges_and_corners(self):
        for index in (0, 1):
            car = Car(450, 300, 0)
            x, y = map(int, sensor_points(car)[index])
            for size in (21, 31, 32, 33, 97):
                low = -(size // 2)
                high = low + size - 1
                track = self.track.copy()
                track.fill((255, 255, 255))
                track.fill((40, 40, 40), (x + low, y + low, size, size))
                for dx in (low, 0, high):
                    for dy in (low, 0, high):
                        with self.subTest(probe=index, size=size, dx=dx, dy=dy):
                            car.x, car.y = 450 + dx, 300 + dy
                            self.assertTrue(on_line(track, *sensor_points(car)[index]))
                            self.assertEqual(read_sensors(car, track), [False, False])

    def test_hollow_square_track_and_attached_line_stay_visible(self):
        car = Car(450, 300, 0)
        x, y = map(int, sensor_points(car)[0])
        track = self.track.copy()
        track.fill((255, 255, 255))
        track.fill((40, 40, 40), (x, y, 33, 33))
        track.fill((255, 255, 255), (x + 2, y + 2, 29, 29))
        self.assertTrue(read_sensors(car, track)[0])

        track.fill((40, 40, 40), (x, y, 33, 33))
        track.fill((40, 40, 40), (x + 33, y + 16, 40, 1))
        self.assertTrue(read_sensors(car, track)[0])

    def test_moving_past_isolated_spots_does_not_delay_line_loss_stop(self):
        for size in (0, 7, 21, 31, 32, 33):
            with self.subTest(size=size):
                self.track = type(self).track.copy()
                self.track.fill((255, 255, 255))
                car = Car(450, 300, 0)
                car.speed = 8
                x, y = map(int, sensor_points(car)[0])
                if size:
                    rect = (x + 20 - size // 2, y - size // 2, size, size)
                    self.track.fill((40, 40, 40), rect)

                steer = distance = 0.0
                detections = 0
                for frame in range(1, 91):
                    detections += any(read_sensors(car, self.track))
                    old_x, old_y = car.x, car.y
                    steer = self.advance(car, steer)
                    distance += math.hypot(car.x - old_x, car.y - old_y)
                    if car.line_entry.mode == "stopped":
                        break
                else:
                    self.fail(f"spot={size}: no stop within 90 frames")
                print(f"spot={size} detections={detections} stop={frame} distance={distance:.1f}px")
                self.assertEqual((detections, frame), (0, 30))
                self.assertAlmostEqual(distance, 58.0)

    def run_laps(self, start, must_join, speed=2.0):
        car = Car(*start)
        car.speed = speed
        slowest, fastest = math.inf, 0.0
        previous = 0.0
        laps = gate = off_line = 0
        tracking = not must_join
        crossed_start = not must_join
        entered_turn = False
        for frame in range(1, 6501):
            old_x, old_y = car.x, car.y
            previous = self.advance(car, previous)
            step = math.hypot(car.x - old_x, car.y - old_y)
            slowest, fastest = min(slowest, step), max(fastest, step)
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
        self.assertEqual(car.speed, speed)
        print(f"{start}: speed={speed:g} laps={laps} tracking_off_line={off_line} frames={frame}")
        return slowest, fastest

    def test_original_start(self):
        self.run_laps(START, must_join=False)

    def drive_across_gap(self, width):
        gap_left = 490
        gap_end = gap_left + width
        self.track = type(self).track.copy()
        self.track.fill((255, 255, 255), (gap_left, 60, width, 140))
        car = Car(*START)
        car.speed = 8
        steer = 0.0
        max_lost = 0

        for _ in range(180):
            steer = self.advance(car, steer)
            guard = car.line_entry
            max_lost = max(max_lost, guard.lost_frames)
            if guard.mode == "stopped":
                self.assertEqual(car.speed, 0)
                self.assertLess(car.x, gap_end)
                return "stopped", max_lost
            if car.x >= gap_end + 25 and guard.mode == "follow":
                if on_line(self.track, car.x, car.y) and any(read_sensors(car, self.track)):
                    return "rejoined", max_lost
        self.fail(f"gap={width}px: no stop or confirmed rejoin within 180 frames")

    def test_rejoins_after_short_track_gaps(self):
        for width in (20, 40, 60):
            with self.subTest(width=width):
                result, max_lost = self.drive_across_gap(width)
                print(f"gap={width}px result={result} max_lost={max_lost}")
                self.assertEqual(result, "rejoined")
                self.assertGreater(max_lost, 0)
                self.assertLess(max_lost, 30)

    def test_stops_at_long_track_gap(self):
        result, max_lost = self.drive_across_gap(80)
        print(f"gap=80px result={result} max_lost={max_lost}")
        self.assertEqual((result, max_lost), ("stopped", 30))

    def test_fast_laps_with_curve_slowdown(self):
        for speed in (10, 12):
            with self.subTest(speed=speed):
                slowest, fastest = self.run_laps(START, must_join=False, speed=speed)
                self.assertAlmostEqual(slowest, 8.0)
                self.assertAlmostEqual(fastest, speed)

    def test_requested_speed_returns_and_manual_speed_is_unrestricted(self):
        car = Car(*START)
        car.speed = 12

        def center_only(track, x, y):
            return (x, y) == (car.x, car.y)

        def all_dark(track, x, y):
            return True

        for auto, sample, expected in ((True, center_only, 8), (True, all_dark, 12),
                                       (True, center_only, 8), (False, center_only, 12)):
            old_x, old_y = car.x, car.y
            car.line_entry.drive(car, self.track, [True, True], 0.0, auto, sample)
            self.assertAlmostEqual(math.hypot(car.x - old_x, car.y - old_y), expected)
            self.assertEqual(car.speed, 12)
            self.assertEqual(car.line_entry.curve_limited, expected == 8)

    def test_perpendicular_entry_at_right_edge(self):
        self.run_laps((740, 300, 0), must_join=True)

    def test_perpendicular_entry_at_top_edge(self):
        self.run_laps((450, 170, -90), must_join=True)

    def test_perpendicular_entry_at_left_edge(self):
        self.run_laps((160, 300, 180), must_join=True)

    def test_perpendicular_entry_at_bottom_edge(self):
        self.run_laps((450, 430, 90), must_join=True)

    def check_oblique_entry(self, angle, speed=2.0):
        car = Car(740, 300, angle)
        car.speed = speed
        steer = 0.0
        for entry in range(1, 121):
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
        self.assertEqual(car.speed, speed)
        print(f"{angle:+}°: speed={speed:g} entry={entry} off_line=0/600")

    def test_positive_45_degree_entry(self):
        self.check_oblique_entry(45)

    def test_negative_45_degree_entry(self):
        self.check_oblique_entry(-45)

    def test_fast_oblique_entries(self):
        for angle in (45, -45):
            with self.subTest(angle=angle):
                self.check_oblique_entry(angle, speed=12)

    def test_partial_near_reading_limits_speed_even_with_dark_lookahead(self):
        car = Car(*START)
        car.speed = 12

        def all_dark(track, x, y):
            return True

        # Start with the handoff from approach to follow on the dark strip.
        car.line_entry.mode = "approach"
        for readings, expected in (([False, True], 8), ([True, False], 8), ([True, True], 12)):
            old_x, old_y = car.x, car.y
            car.line_entry.drive(car, self.track, readings, 0.0, True, all_dark)
            self.assertEqual(car.line_entry.mode, "follow")
            self.assertAlmostEqual(math.hypot(car.x - old_x, car.y - old_y), expected)
            self.assertEqual(car.speed, 12)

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

    def test_distance_to_stop_after_losing_the_line(self):
        def blank(track, x, y):
            return False

        for speed in (0, 1, 2, 8, 12):
            with self.subTest(speed=speed):
                car = Car(*START)
                car.speed = speed
                steer = self.advance(car)
                distance = 0.0
                for frame in range(1, 31):
                    previous_x, previous_y = car.x, car.y
                    steer = car.line_entry.drive(car, self.track, [False, False], steer, True, blank)
                    step = math.hypot(car.x - previous_x, car.y - previous_y)
                    distance += step
                    if frame < 30:
                        self.assertAlmostEqual(step, min(speed, 2))
                        self.assertEqual(car.speed, speed)
                        self.assertNotEqual(car.line_entry.mode, "stopped")
                    else:
                        self.assertEqual(step, 0)
                        self.assertEqual(car.speed, 0)
                        self.assertEqual(car.line_entry.mode, "stopped")
                self.assertAlmostEqual(distance, 29 * min(speed, 2))
                print(f"speed={speed} stop_frame={frame} distance={distance:.1f}px")

    def test_speed_recovers_as_the_near_sensors_find_the_line(self):
        def all_dark(track, x, y):
            return True

        car = Car(*START)
        car.speed = 12
        for readings, auto, expected_step, lost_frames in (
            ([False, False], True, 2, 1),
            ([False, True], True, 8, 0),
            ([True, True], True, 12, 0),
            ([False, False], True, 2, 1),
            ([False, False], False, 12, 0),
        ):
            old_x, old_y = car.x, car.y
            steer = car.line_entry.drive(car, self.track, readings, 1.0, auto, all_dark)
            self.assertEqual(steer, 1.0)
            self.assertAlmostEqual(math.hypot(car.x - old_x, car.y - old_y), expected_step)
            self.assertEqual(car.line_entry.lost_frames, lost_frames)
            self.assertEqual(car.speed, 12)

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
