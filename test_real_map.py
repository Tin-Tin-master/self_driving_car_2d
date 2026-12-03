"""Check source coordinates, directional routing and the actual bundled Yerevan journeys."""

import math
import unittest

from real_map import Projection, _missions, make_real_city, read_map
from vehicle_path import LanePath, WORLD_PER_METRE


def fixture():
    # 3→2 is a reverse-way segment. 1→2→3 would otherwise be a shortcut.
    nodes = {
        1: (40.18, 44.51),
        2: (40.18, 44.511),
        3: (40.18, 44.512),
        4: (40.181, 44.511),
    }
    elements = [dict(type="node", id=n, lat=p[0], lon=p[1]) for n, p in nodes.items()]
    for wid, refs, extra in [
        (110, [1, 2], {"oneway": "yes", "maxspeed": "30"}),
        (111, [2, 3], {"oneway": "-1", "maxspeed:backward": "20 mph"}),
        (
            112,
            [2, 4],
            {"maxspeed:forward": "40", "maxspeed:backward": "50", "maxspeed": "60"},
        ),
        (113, [4, 3], {}),
    ]:
        tags = {"highway": "residential", "name": f"Street {wid}"} | extra
        elements.append(dict(type="way", id=wid, nodes=refs, tags=tags))
    return dict(elements=elements)


class RealMapTests(unittest.TestCase):
    def test_projection_round_trip_and_local_metric_scale(self):
        transform = Projection(40.18, 44.51)
        ref = transform.project(40.18, 44.51)
        east = transform.project(40.18, 44.511)
        north = transform.project(40.181, 44.51)
        self.assertEqual(ref, (0, 0))
        self.assertAlmostEqual(east[0] / WORLD_PER_METRE, 85.17, delta=0.05)
        self.assertAlmostEqual(north[1] / WORLD_PER_METRE, -111.04, delta=0.06)
        self.assertAlmostEqual(east[1], 0.0)
        for lat, lon in [(40.181, 44.521), (40.185, 44.509), (40.189, 44.516)]:
            out = transform.unproject(*transform.project(lat, lon))
            self.assertAlmostEqual(out[0], lat, places=10)
            self.assertAlmostEqual(out[1], lon, places=10)

    def test_routing_oneways_closure_direction_and_speed_units(self):
        c = read_map(fixture())
        a, b, d, t = (c.osm_nodes.index(i) for i in (1, 2, 3, 4))
        self.assertEqual(c.route(a, d), [a, b, t, d])
        self.assertEqual(c.route(b, a), [])
        self.assertEqual(c.route(a, d, [(t, b)]), [])
        self.assertEqual(c.route(d, b), [d, b])
        self.assertIsNone(c.speed_limit_mps(b, d))
        self.assertAlmostEqual(c.speed_limit_mps(d, b), 20 * 0.44704)
        self.assertAlmostEqual(c.speed_limit_mps(b, t), 40 / 3.6)
        self.assertAlmostEqual(c.speed_limit_mps(t, b), 50 / 3.6)
        self.assertIsNone(c.speed_limit_mps(t, d))

    def test_via_node_restriction_and_incoming_heading_change_result(self):
        d = fixture()
        d["elements"].append(
            dict(
                type="relation",
                id=200,
                tags={"type": "restriction", "restriction": "no_left_turn"},
                members=[
                    {"type": "way", "ref": 110, "role": "from"},
                    {"type": "node", "ref": 2, "role": "via"},
                    {"type": "way", "ref": 112, "role": "to"},
                ],
            )
        )
        c = read_map(d)
        a, b, dest = (c.osm_nodes.index(i) for i in (1, 2, 4))
        self.assertEqual(c.route(a, dest), [])
        self.assertEqual(c.route(b, dest), [b, dest])
        self.assertEqual(c.route(b, dest, previous=a), [])
        self.assertFalse(c.legal_route([a, b, dest]))

    def test_body_sweep_rejects_a_drivable_turn_that_clips_a_solid_building(self):
        c = make_real_city(17)
        old_fleet_route = (107, 105, 102, 170, 218, 5, 3, 252, 253, 259)
        self.assertTrue(c.legal_route(old_fleet_route))
        self.assertFalse(c.has_body_clearance(old_fleet_route))
        # The risk depends on the direction/curve through its neighboring nodes.
        # The original surveyed edge remains on the map and is not globally blocked.
        self.assertIn(102, c.neighbors[105])
        self.assertTrue(c.has_body_clearance((105, 102)))

    def test_original_points_named_streets_source_and_rings(self):
        c = make_real_city(17)
        self.assertEqual(len(c.nodes), 282)
        self.assertGreater(len(c.edges), 300)
        self.assertEqual(len(c.map_buildings), 947)
        self.assertEqual(c.osm_nodes[c.start], 632031937)
        self.assertEqual(c.geo_points[c.start], (40.1879657, 44.5206272))
        self.assertEqual(c.geo_points[c.goal], (40.1861561, 44.5162827))
        route = c.route(c.start, c.goal)
        self.assertEqual(c.street_name(*route[:2]), "Տերյան փողոց")
        self.assertEqual(c.street_name(*c.demo_block), "Բայրոնի փողոց")
        self.assertIn("OpenStreetMap", c.map_meta["attribution"])
        self.assertAlmostEqual(
            c.route_length(route) / WORLD_PER_METRE, 485.4, delta=1.0
        )
        self.assertGreater(len(c.speed_limits), 100)
        self.assertTrue(c.forbidden)
        for road in c.map_roads:
            self.assertLess(math.dist(road["points"][0], c.nodes[road["a"]]), 0.001)
            self.assertLess(math.dist(road["points"][-1], c.nodes[road["b"]]), 0.001)
            self.assertEqual(len(road["limitsKmh"]), len(road["directions"]))
            self.assertEqual(road["oneway"], len(road["directions"]) == 1)
            for i, (a, b) in enumerate(road["directions"]):
                self.assertIn(b, c.neighbors[a])
                cap = c.speed_limit_mps(a, b)
                if cap is not None:
                    self.assertAlmostEqual(cap, road["limitsKmh"][i] / 3.6, places=3)

    def test_all_curated_pairs_route_and_detour_on_legal_connected_streets(self):
        pairs = set()
        for seed in range(17, 17 + len(_missions())):
            c = make_real_city(seed)
            route = c.route(c.start, c.goal)
            detour = c.detour_route
            with self.subTest(seed=seed):
                self.assertTrue(c.legal_route(route))
                self.assertTrue(c.legal_route(detour))
                split = route.index(c.demo_block[0])
                self.assertEqual(route[: split + 1], detour[: split + 1])
                self.assertNotIn(c.demo_block, list(zip(detour, detour[1:])))
                self.assertEqual(detour[-1], c.goal)
                self.assertGreaterEqual(
                    c.route_length(detour), c.route_length(route) - 0.00001
                )
                for path in (route, detour):
                    self.assertTrue(c.has_body_clearance(path))
                    self.assertGreater(LanePath([c.nodes[n] for n in path]).length, 300)
                pairs.add((c.start, c.goal))
        self.assertEqual(len(pairs), len(_missions()))


if __name__ == "__main__":
    unittest.main()
