"""Check what the normal city player exports at closure, detection, and final rest."""
import unittest

from city_recording import record_trip


class RealRecordingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.clear = record_trip(17, "real")
        cls.fog = record_trip(17, "real", "fog")

    def test_map_geometry_attribution_and_route_versions(self):
        trip = self.clear
        scene = trip["scene"]
        self.assertIn("OpenStreetMap", scene["real"]["attribution"])
        self.assertTrue(scene["real"]["roads"] and scene["real"]["buildings"])
        self.assertEqual(scene["real"]["roads"], self.fog["scene"]["real"]["roads"])
        self.assertEqual(set(scene["driveRoutes"]), {0, 1})
        self.assertNotEqual(scene["driveRoutes"][0], scene["driveRoutes"][1])
        frames = trip["frames"]
        old = next(frame for frame in frames if frame["routeVersion"] == 0)
        new = next(frame for frame in frames if frame["routeVersion"] == 1)
        block = new["blocked"][0]
        edge = {block["a"], block["b"]}
        self.assertFalse(old["blocked"])
        self.assertTrue(any({a,b} == edge for a,b in zip(old["path"],old["path"][1:])))
        self.assertTrue(all({a,b} != edge for a,b in zip(new["path"],new["path"][1:])))
        self.assertTrue(new["streetName"])

    def test_one_timeline_contains_fleet_sensing_and_arrival(self):
        for trip in (self.clear, self.fog):
            frames = trip["frames"]
            self.assertEqual(frames[-1]["state"], "arrived")
            self.assertEqual(frames[-1]["speedMps"], 0)
            self.assertEqual(frames[-1]["visited"][-1], trip["scene"]["goal"])
            self.assertTrue(any(frame["gapM"] is not None for frame in frames))
            self.assertTrue(any(frame["state"] == "signal" for frame in frames))
            records = {r["event"]: r for r in trip["incidents"]}
            for kind in ("pedestrian","animal"):
                seen = records[kind+"_detected"]
                self.assertLessEqual(seen["distanceM"], trip["sightRangeM"]+.002)
                self.assertLess(seen["time"], records[kind+"_yield"]["time"])
                self.assertLess(records[kind+"_yield"]["time"], records[kind+"_clear"]["time"])
                self.assertTrue(any(any(a["kind"]==kind for a in f["actors"]) for f in frames))
        def sensed(trip):
            return next(r["distanceM"] for r in trip["incidents"] if r["event"]=="pedestrian_detected")
        self.assertLess(sensed(self.fog), sensed(self.clear))

    def test_goal_cut_stops_before_arrival_and_open_route_stays_open(self):
        cut = record_trip(17, "real", closure="no_route")
        last = cut["frames"][-1]
        self.assertEqual((last["state"],last["speedMps"]),("no_route",0))
        self.assertNotIn(cut["scene"]["goal"],last["visited"])
        self.assertNotIn("arrived",[code for _,code in cut["events"]])
        opened = record_trip(17, "real", closure="none")
        self.assertEqual(opened["frames"][-1]["state"],"arrived")
        self.assertTrue(all(not f["blocked"] and f["reroutes"]==0 for f in opened["frames"]))
