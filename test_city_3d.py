"""Parity checks for the city recordings plus the local browser entry points."""
import gzip
import json
from threading import Thread
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from city_3d import ASSETS, CityRequest, ThreadingHTTPServer
from city_map import make_city
from city_recording import record_trip
from city_sim import CitySim, FIXED_DT


class RecordingTests(unittest.TestCase):
    def test_3d_trip_uses_the_city_driver_and_signal_phases(self):
        trip = record_trip(17, "mixed")
        scene, frames = trip["scene"], trip["frames"]
        sim = CitySim(make_city(17), "mixed")
        by_tick = {round(frame["t"] / FIXED_DT): frame for frame in frames}
        self.assertEqual(len(by_tick), len(frames))
        samples = 0
        while True:
            frame = by_tick.get(round(sim.time / FIXED_DT))
            if frame:
                samples += 1
                self.assertEqual(frame["state"], sim.state)
                self.assertEqual(frame["path"], sim.path)
                self.assertAlmostEqual(frame["x"], sim.x, places=3)
                self.assertAlmostEqual(frame["z"], sim.y, places=3)
                signals = "".join(sim.light_state(node, horizontal)[0]
                                  for node in scene["lights"] for horizontal in (True, False))
                self.assertEqual(frame["signals"], signals)
                ids = [i for i, actor in enumerate(sim.actors) if actor.active]
                self.assertEqual([actor["id"] for actor in frame["actors"]], ids)
            if sim.finished:
                break
            sim.step(FIXED_DT)
        self.assertEqual(samples, len(frames))
        self.assertEqual(frames[-1]["state"], "arrived")
        self.assertAlmostEqual(frames[-1]["travelled"], sim.distance_travelled, places=3)
        self.assertEqual(trip["events"], [list(e) for e in sim.events])

    def test_closure_changes_the_same_building_at_the_recorded_time(self):
        trip = record_trip(42, "collapse")
        frames, scene = trip["frames"], trip["scene"]
        when = next(t for t, key in trip["events"] if key == "collapse")
        self.assertTrue(all(not f["blocked"] for f in frames if f["t"] < when))
        frame = next(f for f in frames if f["blocked"])
        closure = frame["blocked"][0]
        self.assertEqual(frame["t"], when)
        self.assertEqual(closure["time"], when)
        self.assertIn([closure["a"], closure["b"]], scene["edges"])
        self.assertIn(closure["roof"], {roof["id"] for roof in scene["roofs"]})
        self.assertGreater(frames[-1]["travelled"], scene["initialLength"])


class CityServerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), CityRequest)
        cls.thread = Thread(target=cls.server.serve_forever, kwargs={"poll_interval": .02})
        cls.thread.start()
        cls.url = f"http://127.0.0.1:{cls.server.server_port}"

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.thread.join()
        cls.server.server_close()

    def test_assets_include_browser_entry_and_modules(self):
        for path, (_, mime) in ASSETS.items():
            with self.subTest(path=path), urlopen(self.url + path, timeout=5) as response:
                self.assertEqual(response.headers.get_content_type(), mime.split(";")[0])
                self.assertGreater(len(response.read()), 0)

    def test_replay_is_the_same_with_or_without_compression(self):
        url = self.url + "/api/trip?seed=42&scenario=animal"
        with urlopen(url, timeout=10) as response:
            plain = response.read()
        req = Request(url, headers={"Accept-Encoding": "gzip"})
        with urlopen(req, timeout=10) as response:
            self.assertEqual(response.headers["Content-Encoding"], "gzip")
            self.assertEqual(gzip.decompress(response.read()), plain)
        self.assertEqual(json.loads(plain)["scene"]["seed"], 42)

    def test_invalid_seed_or_scenario_and_unknown_assets(self):
        for path, expected in (("/api/trip?seed=bad", 400),
                               ("/api/trip?seed=9007199254740992", 400),
                               ("/api/trip?scenario=unknown", 400),
                               ("/city_sim.py", 404)):
            with self.subTest(path=path), self.assertRaises(HTTPError) as error:
                urlopen(self.url + path, timeout=5)
            self.assertEqual(error.exception.code, expected)
            error.exception.close()


if __name__ == "__main__":
    unittest.main()
