"""Paint the same course in a full atlas and a forward-facing close-up."""
import math
import random

from route_sim import ANCHOR_SPACING, CAR_HALF_L, CAR_HALF_W, LOOKAHEAD, ROAD_HALF

FIXED = "#ed875d"
RANDOM = "#f3c656"
ACCENT = "#44e8c4"
TURF = "#a7b49b"
ASPHALT = "#344349"


def _overview_frame(road, rect):
    # Smoothstep segments are monotonic between their anchors; their extrema
    # (and the end of a partial last segment) give the exact lateral bounds.
    centers = [road.center(i * ANCHOR_SPACING)
               for i in range(math.ceil(road.length / ANCHOR_SPACING))]
    centers.append(road.center(road.length))
    middle = (min(centers) + max(centers)) / 2
    lateral_span = max(centers) - min(centers) + 2 * (ROAD_HALF + 8)
    scale = min((rect.w - 20) / (road.length + 60), (rect.h - 20) / lateral_span)
    return scale, rect.centerx - road.length * scale / 2, rect.centery - middle * scale


def overview_xy(road, rect, s, d):
    """Screen pixel for a road-relative point. Start is left, finish is right."""
    scale, ox, oy = _overview_frame(road, rect)
    return round(ox + s * scale), round(oy + (road.center(s) + d) * scale)


def _stations(start, end, spacing):
    count = max(1, math.ceil((end - start) / spacing))
    return [start + (end - start) * i / count for i in range(count + 1)]


class RoadAtlas:
    def __init__(self, pg):
        self.pg = pg
        self._maps = {}

    def _terrain(self, screen, road, world, scale):
        draw = self.pg.draw
        screen.fill(TURF)
        rng = random.Random(f"atlas:{road.seed}")
        # World-space contours, planted rows and tree clusters align in both views.
        for station in range(-320, math.ceil(road.length) + 320, 165):
            for sign in (-1, 1):
                center_s = station + rng.randint(-70, 70)
                center_x = road.center(center_s) + sign * rng.randint(150, 430)
                radius = rng.randint(72, 150)
                phase = rng.random() * math.tau
                for ring in range(4):
                    size = radius + ring * 13
                    points = []
                    for i in range(53):
                        a = i * math.tau / 52
                        r = size * (1 + 0.12 * math.sin(3 * a + phase) +
                                    0.07 * math.cos(2 * a - phase))
                        points.append(world(center_s + 1.6 * r * math.cos(a),
                                            center_x + r * math.sin(a)))
                    if ring == 0:
                        draw.polygon(screen, "#9aab91", points)
                    draw.lines(screen, "#94a58d", True, points, 1)
                if rng.random() < 0.4:
                    for row in range(8):
                        x = center_x + row * 6
                        draw.line(screen, "#869b83", world(center_s - 28, x),
                                  world(center_s + 27, x + 12), max(1, round(scale)))
                for _ in range(rng.randint(5, 14)):
                    ts = center_s + rng.gauss(0, 31)
                    tx = center_x + rng.gauss(0, 22)
                    if abs(tx - road.center(ts)) < ROAD_HALF + 18:
                        continue
                    r = max(2, round(rng.randint(5, 11) * scale))
                    px, py = world(ts, tx)
                    draw.circle(screen, "#879a80", (px + 2, py + 2), r + 1)
                    draw.circle(screen, "#6c866e", (px, py), r)
                    draw.circle(screen, "#80977a", (px - r // 4, py - r // 4), max(1, 2 * r // 3))

    def _course(self, screen, road, world, scale):
        draw = self.pg.draw

        def xy(s, d):
            return world(s, road.center(s) + d)

        def band(color, start, end, left, right):
            if end <= start or right <= left:
                return
            ss = _stations(start, end, 14)
            points = [xy(s, left) for s in ss] + [xy(s, right) for s in reversed(ss)]
            draw.polygon(screen, color, points)

        self._terrain(screen, road, world, scale)
        low, high = -22, road.length + 22
        band("#89977f", low, high, -ROAD_HALF - 8, ROAD_HALF + 8)
        band("#c5c4a9", low, high, -ROAD_HALF - 5, ROAD_HALF + 5)
        band(ASPHALT, low, high, -ROAD_HALF, ROAD_HALF)
        for side in (-1, 1):
            edge = side * (ROAD_HALF - 5)
            band("#e6e7cf", low, high, edge - 1, edge + 1)
        for s in range(0, math.ceil(road.length), 46):
            band("#aab1a7", s, min(s + 19, road.length), -1.3, 1.3)

        # A striped start gate and a two-row checkered finish remain distinct
        # even at the smaller map scale. Both gates sit inside the road apron.
        band("#e8eddd", -6, -2, -ROAD_HALF + 5, ROAD_HALF - 5)
        band("#e8eddd", 2, 6, -ROAD_HALF + 5, ROAD_HALF - 5)
        cell = (2 * ROAD_HALF - 12) / 14
        for row in range(2):
            for col in range(14):
                d = -ROAD_HALF + 6 + col * cell
                s = road.length + (row - 1) * cell
                band("#e7eadd" if (row + col) % 2 == 0 else "#233033",
                     s, s + cell, d, d + cell)

        for o in road.obstacles:
            start, end, left, right = o.s0, o.s1, o.left, o.right
            color = FIXED if o.source == "fixed" else RANDOM
            shade = "#ba5f43" if o.source == "fixed" else "#c89b44"
            band("#403c34", start, end, left, right)
            pad = min(1.4, (end - start) / 5, (right - left) / 5)
            band(shade, start + pad, end - pad, left + pad, right - pad)
            band(color, start + pad, end - 2 * pad, left + pad, right - pad)
            # A hazard strip marks the leading face, inside the obstacle.
            depth = min(7, (end - start) * 0.22)
            d = left + 4
            while d + 9 < right:
                points = [xy(start + pad, d), xy(start + pad, d + 5),
                          xy(start + depth, d + 9), xy(start + depth, d + 4)]
                draw.polygon(screen, "#66533c", points)
                d += 16

    def _static(self, mode, road, rect):
        cached = self._maps.get(mode)
        if cached and cached[0] is road and cached[1] == rect.size:
            return cached[2:]
        pg = self.pg
        if mode == "overview":
            image = pg.Surface(rect.size)
            scale, ox, oy = _overview_frame(road, image.get_rect())

            def world(s, lateral):
                return round(ox + s * scale), round(oy + lateral * scale)
        else:
            scale = min(rect.w / 490, rect.h / 233)
            # Store the local panorama in a vertical strip. Scrolling copies
            # just the current viewport, without rebuilding trees or road paint.
            image = pg.Surface((rect.w, math.ceil(road.length * scale) + rect.h + 3))
            ox = rect.w / 2
            oy = round(rect.h * 0.73) + 1 + road.length * scale

            def world(s, lateral):
                return round(ox + lateral * scale), round(oy - s * scale)

        self._course(image, road, world, scale)
        self._maps[mode] = road, rect.size, image, scale, world
        return image, scale, world

    def _live(self, screen, sim, xy, scale, overview):
        draw = self.pg.draw
        horizon = min(sim.s + LOOKAHEAD, sim.road.length)
        if horizon < sim.road.length:
            for d in range(-ROAD_HALF, ROAD_HALF, 17):
                draw.line(screen, "#abc7b7", xy(horizon, d), xy(horizon, min(d + 8, ROAD_HALF)))

        points = []
        for (s0, _), (s1, _) in zip(sim.path, sim.path[1:]):
            lo, hi = max(s0, sim.s), min(s1, horizon)
            if lo < hi:
                points.extend(xy(s, sim.planned_offset(s)) for s in _stations(lo, hi, 8))
        if len(points) > 1:
            draw.lines(screen, "#235d57", False, points, max(2, round(4 * scale)))
            draw.lines(screen, ACCENT, False, points, max(1, round(2 * scale)))

        def body(color, corners):
            draw.polygon(screen, color, [xy(sim.s + ds, sim.d + dd) for ds, dd in corners])

        w, l = CAR_HALF_W, CAR_HALF_L
        if overview:
            center = xy(sim.s, sim.d)
            radius = max(9, round(22 * scale))
            draw.circle(screen, "#153d3c", center, radius + 1, 3)
            draw.circle(screen, "#ecfff2", center, radius, 1)
        body("#133e40", [(-l, -w + 2), (-l, w - 2), (-l + 3, w), (l - 4, w),
                         (l, w - 3), (l, -w + 3), (l - 4, -w), (-l + 3, -w)])
        body(ACCENT, [(-l + 2, -w + 3), (-l + 2, w - 3), (l - 4, w - 1),
                      (l - 1, w - 3), (l - 1, -w + 3), (l - 4, -w + 1)])
        body("#184b50", [(3, -w + 2), (3, w - 2), (9, w - 3), (9, -w + 3)])
        if not overview:
            body("#3b706f", [(-12, -w + 3), (-12, w - 3), (-7, w - 4), (-7, -w + 4)])
            for sign in (-1, 1):
                draw.line(screen, "#f8ffe9", xy(sim.s + l - 3, sim.d + sign * (w - 5)),
                          xy(sim.s + l - 3, sim.d + sign * (w - 2)), 2)
                draw.line(screen, "#fc946f", xy(sim.s - l + 2, sim.d + sign * (w - 5)),
                          xy(sim.s - l + 2, sim.d + sign * (w - 2)), 2)

    def draw_overview(self, screen, rect, sim):
        image, scale, world = self._static("overview", sim.road, rect)
        screen.blit(image, rect.topleft)

        def xy(s, d):
            px, py = world(s, sim.road.center(s) + d)
            return rect.x + px, rect.y + py

        old_clip = screen.get_clip()
        screen.set_clip(rect)
        self._live(screen, sim, xy, scale, True)
        screen.set_clip(old_clip)

    def draw_follow(self, screen, rect, sim):
        image, scale, world = self._static("follow", sim.road, rect)
        source_y = 1 + round((sim.road.length - sim.s) * scale)
        source = self.pg.Rect(0, source_y, rect.w, rect.h)
        screen.blit(image, rect.topleft, source)

        def xy(s, d):
            px, py = world(s, sim.road.center(s) + d)
            return rect.x + px, rect.y + py - source_y

        old_clip = screen.get_clip()
        screen.set_clip(rect)
        self._live(screen, sim, xy, scale, False)
        screen.set_clip(old_clip)
