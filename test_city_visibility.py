"""Check the controlled crossing, the driver's measurements and the browser feed."""
import json
import math
import unittest
from threading import Thread
from urllib.error import HTTPError
from urllib.request import urlopen

from city_3d import CityRequest, ThreadingHTTPServer
from city_map import make_city
from city_recording import record_trip
from city_sim import BRAKING, FIXED_DT
from city_visibility import VisibilitySim, visible


def car_to_walker(sim, walker):
    """Distance between the walker's center and the nearest point on the car."""
    dx, dy = walker.x - sim.x, walker.y - sim.y
    cos_h, sin_h = math.cos(sim.heading), math.sin(sim.heading)
    along = abs(dx * cos_h + dy * sin_h)
    across = abs(-dx * sin_h + dy * cos_h)
    return math.hypot(max(0, along - 7), max(0, across - 4))


class VisibilityModelTests(unittest.TestCase):
    def test_forward_sensor_excludes_side_rear_and_beyond_range(self):
        origin = (5, 7)
        heading = math.pi / 2
        # With this heading +y is forward and either 45 degree edge is in view.
        for target in ((5, 45), (6, 8), (4, 8)):
            self.assertTrue(visible(origin, heading, target, 38), target)
        for target in ((5, 45.01), (6.001, 8), (5, 6), (6, 7), origin):
            self.assertFalse(visible(origin, heading, target, 38), target)

    def test_crossing_stop_respects_the_braking_limit_up_to_zero_speed(self):
        for weather in ("clear", "fog"):
            with self.subTest(weather=weather):
                sim = VisibilitySim(make_city(17), weather)
                brake_start = None
                for _ in range(round(30 / FIXED_DT)):
                    before = sim.speed
                    sim.step(FIXED_DT)
                    measures = sim.visibility_metrics()
                    if measures["reactedAt"] is not None:
                        if brake_start is None:
                            brake_start = sim.distance_travelled, sim.speed
                        self.assertLessEqual(before - sim.speed, BRAKING * FIXED_DT + 1e-7,
                                             f"Excess braking at {sim.time:.3f}s")
                    if measures["stoppedAt"] is not None:
                        break
                self.assertIsNotNone(measures["stoppedAt"])
                start_distance, start_speed = brake_start
                self.assertAlmostEqual(sim.distance_travelled - start_distance,
                                       start_speed ** 2 / (2 * BRAKING), places=6)

    def test_weather_changes_sensing_but_not_the_pedestrian_or_the_city(self):
        city = make_city(17)
        clear, fog = (VisibilitySim(city, w) for w in ("clear", "fog"))
        self.assertEqual(clear.path, fog.path)
        self.assertEqual(clear.crossing_point, fog.crossing_point)
        self.assertEqual((clear.x, clear.y, clear.speed), (fog.x, fog.y, fog.speed))
        walker_seen = False
        for _ in range(round(120 / FIXED_DT)):
            clear.step(FIXED_DT)
            fog.step(FIXED_DT)
            self.assertEqual(clear.pedestrian is None, fog.pedestrian is None)
            if clear.pedestrian is None:
                continue
            first, second = clear.pedestrian, fog.pedestrian
            self.assertEqual((first.x, first.y, first.active), (second.x, second.y, second.active))
            if first.active:
                walker_seen = True
            elif walker_seen:
                break
        self.assertTrue(walker_seen)
        self.assertFalse(clear.pedestrian.active)
        sunny, misty = clear.visibility_metrics(), fog.visibility_metrics()
        self.assertEqual(sunny["spawnedAt"], misty["spawnedAt"])
        self.assertLess(sunny["detectedAt"], misty["detectedAt"])
        self.assertGreater(sunny["detectedDistance"], misty["detectedDistance"])
        self.assertGreater(sunny["detectedSpeed"], misty["detectedSpeed"])

    def test_detection_stop_and_release_match_observed_positions(self):
        for weather in ("clear", "fog"):
            with self.subTest(weather=weather):
                sim = VisibilitySim(make_city(17), weather)
                detected = stopped = moved_again = False
                minimum_clearance = math.inf
                for _ in range(round(120 / FIXED_DT)):
                    sim.step(FIXED_DT)
                    measures = sim.visibility_metrics()
                    actor = sim.pedestrian
                    if actor is not None and actor.active:
                        minimum_clearance = min(minimum_clearance, car_to_walker(sim, actor))
                    if measures["detectedAt"] is None:
                        self.assertIsNone(measures["reactedAt"])
                        self.assertNotEqual(sim.state, "pedestrian")
                    elif not detected:
                        self.assertTrue(actor.active)
                        distance = math.hypot(actor.x - sim.x, actor.y - sim.y)
                        self.assertAlmostEqual(measures["detectedAt"], sim.time, delta=.001)
                        self.assertAlmostEqual(measures["detectedSpeed"], sim.speed, delta=.001)
                        self.assertAlmostEqual(measures["detectedDistance"], distance, delta=.001)
                        self.assertLessEqual(distance, measures["range"] + 1e-6)
                        detected = True
                    if measures["stoppedAt"] is not None and not stopped:
                        self.assertTrue(actor.active)
                        self.assertAlmostEqual(sim.speed, 0.0)
                        self.assertAlmostEqual(measures["stoppedAt"], sim.time, delta=.001)
                        dx, dy = sim.crossing_point[0] - sim.x, sim.crossing_point[1] - sim.y
                        ux, uy = sim.crossing_axis
                        gap = dx * ux + dy * uy - 7
                        self.assertGreater(gap, 0)
                        self.assertAlmostEqual(measures["stopGap"], gap, delta=.001)
                        stopped = True
                    if stopped and measures["resumedAt"] is not None and sim.speed > 1:
                        moved_again = True
                    if sim.finished:
                        break
                self.assertEqual(sim.state, "arrived")
                self.assertTrue(detected and stopped and moved_again)
                self.assertGreater(minimum_clearance, 2)
                self.assertGreaterEqual(measures["reactedAt"] - measures["detectedAt"] + .001,
                                        measures["reactionDelay"])
                self.assertLessEqual(measures["reactedAt"], measures["stoppedAt"])
                self.assertLess(measures["stoppedAt"], measures["resumedAt"])


class VisibilityFeedTests(unittest.TestCase):
    def test_browser_compares_two_runs_of_the_same_city(self):
        dry = record_trip(17, "visibility", "clear")
        fog = record_trip(17, "visibility", "fog")
        self.assertEqual(dry["scene"], fog["scene"])
        self.assertEqual(dry["experiment"]["runs"], fog["experiment"]["runs"])
        for weather, trip in (("clear", dry), ("fog", fog)):
            with self.subTest(weather=weather):
                self.assertEqual(trip["experiment"]["weather"], weather)
                result = trip["experiment"]["runs"][weather]
                frames = {round(f["t"], 3): f for f in trip["frames"]}
                observed = frames[round(result["detectedAt"], 3)]
                self.assertAlmostEqual(observed["speed"], result["detectedSpeed"], delta=.002)
                stopped = frames[round(result["stoppedAt"], 3)]
                self.assertEqual(stopped["speed"], 0)
                self.assertEqual(trip["frames"][-1]["state"], "arrived")
        ordinary = record_trip(17, "mixed")
        self.assertNotIn("experiment", ordinary)
        self.assertEqual(ordinary, record_trip(17, "mixed", "clear"))

    def test_http_keeps_weather_variants_separate_and_rejects_unknown_weather(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), CityRequest)
        thread = Thread(target=server.serve_forever, kwargs={"poll_interval": .02})
        thread.start()
        url = f"http://127.0.0.1:{server.server_port}/api/trip?seed=17&scenario=visibility&weather="
        try:
            for weather in ("fog", "clear", "fog"):
                with urlopen(url + weather, timeout=10) as response:
                    self.assertEqual(json.load(response)["experiment"]["weather"], weather)
            with self.assertRaises(HTTPError) as error:
                urlopen(url + "mistake", timeout=5)
            self.assertEqual(error.exception.code, 400)
            error.exception.close()
        finally:
            server.shutdown()
            thread.join()
            server.server_close()


if __name__ == "__main__":
    unittest.main()
