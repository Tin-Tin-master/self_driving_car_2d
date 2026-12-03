"""Checks for the always-visible course map (model distances are pixels)."""
from types import SimpleNamespace
import unittest

from road_atlas import RoadAtlas, overview_xy
from route_sim import CAR_HALF_L, CAR_HALF_W, ROAD_HALF, Obstacle, Road, Simulation, make_road


def viewport(x, y, w, h):
    """Geometry compatible with the rectangle used by the display."""
    return SimpleNamespace(x=x, y=y, w=w, h=h, width=w, height=h,
                           left=x, right=x+w, top=y, bottom=y+h,
                           centerx=x+w//2, centery=y+h//2)


class OverviewTests(unittest.TestCase):
    def test_complete_course_edges_obstacles_and_vehicle_fit(self):
        for rect in (viewport(28, 110, 1104, 213), viewport(13, 19, 640, 135)):
            for seed in (0, 2, 6, 42, 97):
                with self.subTest(rect=(rect.w, rect.h), seed=seed):
                    road = make_road(seed, "mixed")
                    # Check the curves between obstacle groups, plus the car's
                    # foremost/rearmost corners as it leaves and finishes.
                    points = [(s, d) for s in range(0, int(road.length) + 1, 16)
                              for d in (-ROAD_HALF, ROAD_HALF)]
                    points += [(gate + ds, d) for gate in (0, road.length)
                               for ds in (-CAR_HALF_L, CAR_HALF_L)
                               for d in (-CAR_HALF_W, CAR_HALF_W)]
                    points += [(s, d) for obj in road.obstacles
                               for s in (obj.s0, obj.s1) for d in (obj.left, obj.right)]
                    for s, d in points:
                        x, y = overview_xy(road, rect, s, d)
                        self.assertTrue(rect.left <= x < rect.right and rect.top <= y < rect.bottom,
                                        (s, d, x, y))
                    start, _ = overview_xy(road, rect, 0, 0)
                    finish, _ = overview_xy(road, rect, road.length, 0)
                    self.assertGreater(finish - start, 0.65 * rect.w)

    def test_obstacle_gaps_and_road_use_the_same_scale_in_both_axes(self):
        road = make_road(42, "pass")
        rect = viewport(28, 110, 1104, 213)
        s = road.length / 2
        a = overview_xy(road, rect, s, -30)
        b = overview_xy(road, rect, s, 30)
        c = overview_xy(road, rect, s + 60, -30)
        self.assertEqual(a[0], b[0])
        self.assertGreater(b[1], a[1])
        self.assertGreater(c[0], a[0])
        # Endpoints are rounded to display pixels.
        self.assertAlmostEqual(b[1] - a[1], c[0] - a[0], delta=2)

    def test_distant_custom_obstacle_is_drawn_before_and_after_moving(self):
        try:
            import pygame
        except ModuleNotFoundError as error:
            if error.name != "pygame":
                raise
            self.skipTest("Pygame is needed to check rendered pixels")

        obstacle = Obstacle(1730, 1810, -80, -20)
        roads = (Road(17, 2240, ()), Road(17, 2240, (obstacle,)))
        cars = [Simulation(road) for road in roads]
        rect = pygame.Rect(28, 110, 1104, 213)
        probe = overview_xy(roads[1], rect, 1770, -50)
        detail = pygame.Rect(probe[0] - 4, probe[1] - 4, 9, 9)
        atlas = RoadAtlas(pygame)
        for elapsed in (0, 2):
            crops = []
            for car in cars:
                car.step(elapsed)
                self.assertFalse(car.seen_obstacles)
                screen = pygame.Surface((1160, 760))
                atlas.draw_overview(screen, rect, car)
                crops.append(pygame.image.tobytes(screen.subsurface(detail), "RGB"))
            self.assertNotEqual(crops[0], crops[1], elapsed)


if __name__ == "__main__":
    unittest.main()
