"""Lane geometry regressions for the SI vehicle model."""
import math
import unittest

from city_map import make_city
from vehicle_path import LanePath, WORLD_PER_METRE


class VehiclePathTests(unittest.TestCase):
    def test_right_lane_and_metric_scale_in_both_directions(self):
        ahead = LanePath([(0, 0), (120, 0)])
        back = LanePath([(120, 0), (0, 0)])
        self.assertEqual(WORLD_PER_METRE, 3.0)
        self.assertAlmostEqual(ahead.length, 40.0)
        for path, expected_y in ((ahead, 1.9), (back, -1.9)):
            pose = path.pose(20.0)
            self.assertAlmostEqual(pose.x, 20.0)
            self.assertAlmostEqual(pose.y, expected_y)
            self.assertAlmostEqual(pose.curvature, 0.0)

    def test_signed_curvature_arc_length_and_tangent_across_joins(self):
        # Both right and left turns, including headings crossing the +/-pi seam.
        route = [(90, 240), (90, 120), (0, 120), (0, 0), (-90, 12)]
        path = LanePath(route)
        self.assertLess(path.pose(path.node_stations[1]).curvature, 0.0)
        self.assertGreater(path.pose(path.node_stations[2]).curvature, 0.0)
        h = 0.0001
        for i in range(1, math.ceil(path.length * 4) - 1):
            s = i / 4
            lo, p, hi = (path.pose(s + delta) for delta in (-h, 0, h))
            self.assertAlmostEqual((hi.x - lo.x) / (2 * h), math.cos(p.heading), places=7)
            self.assertAlmostEqual((hi.y - lo.y) / (2 * h), math.sin(p.heading), places=7)
            self.assertAlmostEqual((hi.heading - lo.heading) / (2 * h), p.curvature, places=6)
        # Sample both sides of each analytic join; headings must not wrap by 2 pi.
        for station in path._starts[1:]:
            lo, hi = path.pose(station - h), path.pose(station + h)
            self.assertLess(abs(lo.heading - hi.heading), 4e-5)
            self.assertLess(abs(lo.curvature - hi.curvature), 1.1e-5)
            self.assertAlmostEqual(math.hypot(hi.x - lo.x, hi.y - lo.y), 2*h, places=8)
        self.assertLessEqual(path.curvature_limit(0, path.length), 1/5.5 + 1e-10)
        self.assertAlmostEqual(path.curvature_limit(0, 5), 0.0)

    def test_physical_stop_line_and_route_station_index(self):
        path = LanePath([(0, 0), (120, 0), (124, 100), (240, 109)])
        s = path.stop_station(1, 12)
        self.assertAlmostEqual(path.pose(s).x, 40 - 12, places=7)
        self.assertEqual(path.edge_index(s), 0)
        for i, station in enumerate(path.node_stations[1:-1], 1):
            self.assertEqual(path.edge_index(station - .001), i - 1)
            self.assertEqual(path.edge_index(station + .001), i)
        self.assertAlmostEqual(path.node_stations[-1], path.length)

    def test_seeded_paths_fit_streets_and_end_on_right_hand_lane(self):
        # The 3D road surface extends 17 world units on either side of its axis.
        for seed in (0, 1, 2, 17, 42, 70, 113):
            city = make_city(seed)
            points = [city.nodes[n] for n in city.route(city.start, city.goal)]
            path = LanePath(points)
            streets = []
            for a, b in zip(points, points[1:]):
                x, y = a[0] / WORLD_PER_METRE, a[1] / WORLD_PER_METRE
                dx, dy = (b[0] - a[0]) / WORLD_PER_METRE, (b[1] - a[1]) / WORLD_PER_METRE
                streets.append((x, y, dx, dy, dx*dx + dy*dy))
            for station in range(math.floor(path.length) + 1):
                pose = path.pose(station)
                def offset_sq(street):
                    x, y, dx, dy, length_sq = street
                    f = min(1, max(0, ((pose.x-x)*dx + (pose.y-y)*dy)/length_sq))
                    return (pose.x-x-dx*f)**2 + (pose.y-y-dy*f)**2
                self.assertLess(min(map(offset_sq, streets)), (17 / WORLD_PER_METRE)**2, seed)
            end = path.pose(path.length)
            x, y = points[-1]
            self.assertAlmostEqual(end.x, x / WORLD_PER_METRE - 1.9 * math.sin(end.heading))
            self.assertAlmostEqual(end.y, y / WORLD_PER_METRE + 1.9 * math.cos(end.heading))


if __name__ == "__main__":
    unittest.main()
