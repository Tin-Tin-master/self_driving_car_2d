"""Seeded obstacle course. Run python3 road_demo.py --help for replay options."""
import argparse
import math
import secrets

from route_sim import (
    CAR_HALF_L, CAR_HALF_W, CLEARANCE, LOOKAHEAD, ROAD_HALF, SCENARIOS,
    Obstacle, Road, Simulation, make_road,
)

WIDTH, HEIGHT = 900, 600
FIELD = 590
ANCHOR = 460
SCALE = 1.05
DT = 1 / 120
SCENE_NAMES = {
    "mixed": ("Խառը խոչընդոտներ", "Mixed obstacles"),
    "pass": ("Ազատ անցում", "Open passage"),
    "blocked": ("Փակ ճանապարհ", "Blocked road"),
    "random": ("Պատահական խոչընդոտներ", "Random obstacles"),
    "clear": ("Ազատ ճանապարհ", "Clear road"),
}
STATES = {
    "driving": (("Ընթացքի մեջ", "Driving"), "#6ce0bb"),
    "braking": (("Արգելակում է", "Braking"), "#ffd178"),
    "stopped": (("Կանգ է առել", "Stopped"), "#ff9989"),
    "finished": (("Հասել է ավարտին", "Finished"), "#81daee"),
    "paused": (("Դադար", "Paused"), "#c0b1fc"),
}
FIXED = "#f08a60"
RANDOM = "#e9c26d"
ACCENT = "#67dcb6"
TEXT = "#ecf3f0"
MUTED = "#a4b9b7"


def sample_range(start, end, spacing=9):
    """Include both ends, even on narrow obstacle and vehicle polygons."""
    count = max(1, math.ceil((end - start) / spacing))
    return [start + (end - start) * i / count for i in range(count + 1)]


def decision_label(sim, paused):
    if paused or sim.status != "driving":
        return STATES["paused" if paused else sim.status]
    upcoming = [o for o in sim.seen_obstacles if o.s1 + CAR_HALF_L > sim.s]
    if not upcoming:
        return STATES["driving"]
    station = max(sim.s, upcoming[0].s0)
    if station > sim.path[-1][0]:
        return (("Առջևում փակ է", "Blocked ahead"), "#ffd178")
    offset = sim.planned_offset(station)
    alongside = [o for o in upcoming if o.s0 - CAR_HALF_L <= station <= o.s1 + CAR_HALF_L]
    obstacle_on_left = any(o.right < offset for o in alongside)
    obstacle_on_right = any(o.left > offset for o in alongside)
    if obstacle_on_left and obstacle_on_right:
        return (("Կանցնի արանքով", "Through the gap"), ACCENT)
    if obstacle_on_left:
        return (("Կանցնի աջից", "Passing on the right"), ACCENT)
    if obstacle_on_right:
        return (("Կանցնի ձախից", "Passing on the left"), ACCENT)
    return STATES["driving"]


class View:
    def __init__(self, pg, screen):
        self.pg = pg
        self.screen = screen
        font_path = None
        for family in ("dejavusans", "freesans", "unifont", "notosansarmenian"):
            path = pg.font.match_font(family)
            if path and all(pg.font.Font(path, 16).metrics("ԱՃր0Nm")):
                font_path = path
                break
        self.lang = 0 if font_path else 1
        self.fonts = {size: pg.font.Font(font_path, size) for size in (14, 16, 19, 24, 30)}

    def text(self, value, x, y, size=16, color=TEXT, right=False):
        if isinstance(value, tuple):
            value = value[self.lang]
        image = self.fonts[size].render(str(value), True, color)
        self.screen.blit(image, (x - image.get_width() if right else x, y))

    def draw(self, sim, scenario, paused):
        pg, screen = self.pg, self.screen
        road = sim.road

        def xy(s, d):
            return (round(FIELD / 2 + (road.center(s) + d) * SCALE),
                    round(ANCHOR - (s - sim.s) * SCALE))

        def band(color, s0, s1, left, right):
            if s1 <= s0 or right <= left:
                return
            stations = sample_range(s0, s1)
            points = [xy(s, left) for s in stations]
            points.extend(xy(s, right) for s in reversed(stations))
            pg.draw.polygon(screen, color, points)

        screen.fill("#101b22")
        screen.set_clip((0, 0, FIELD, HEIGHT))
        for x in range(22, FIELD, 52):
            pg.draw.line(screen, "#1b2b31", (x, 0), (x, HEIGHT))
        grid_y = round(ANCHOR + sim.s * SCALE) % 52
        for y in range(grid_y, HEIGHT, 52):
            pg.draw.line(screen, "#1b2b31", (0, y), (FIELD, y))
        near = max(-25, sim.s - (HEIGHT - ANCHOR + 2) / SCALE)
        far = min(road.length + 25, sim.s + (ANCHOR + 2) / SCALE)
        band("#43514f", near, far, -ROAD_HALF - 5, ROAD_HALF + 5)
        band("#303b40", near, far, -ROAD_HALF, ROAD_HALF)
        for side in (-1, 1):
            edge = side * (ROAD_HALF - 3)
            band("#b7c1b4", near, far, edge - 1, edge + 1)
        for s in range(int(near // 49) * 49, math.ceil(far), 49):
            band("#839096", max(near, s), min(far, s + 18), -0.85, 0.85)

        for gate in (0, road.length):
            if near <= gate <= far:
                band("#e6ede6", gate - 2, gate + 2, -ROAD_HALF, ROAD_HALF)

        horizon = sim.s + LOOKAHEAD
        if horizon < road.length:
            for d in range(-ROAD_HALF, ROAD_HALF - 7, 14):
                pg.draw.line(screen, "#9bb1ca", xy(horizon, d), xy(horizon, d + 7))
            hx, hy = xy(horizon, -ROAD_HALF)
            self.text(f"{LOOKAHEAD} px", hx - 6, hy - 10, 14, "#b2c7db", True)

        # Sample the planned lateral offset on the same curved chart as the road.
        line = []
        for (a, _), (b, _) in zip(sim.path, sim.path[1:]):
            start, end = max(a, near, sim.s), min(b, far, horizon)
            if end <= start:
                continue
            for s in sample_range(start, end):
                line.append(xy(s, sim.planned_offset(s)))
        if len(line) >= 2:
            pg.draw.lines(screen, "#5eae99", False, line, 2)

        for obj in road.obstacles:
            lo, hi = max(obj.s0, near), min(obj.s1, far)
            if hi <= lo:
                continue
            color = FIXED if obj.source == "fixed" else RANDOM
            band(color, lo, hi, obj.left, obj.right)
            # Bars stay inside the physical footprint.
            for d in range(math.ceil(obj.left) + 4, math.floor(obj.right) - 2, 13):
                band("#704a37", lo, min(lo + 3, hi), d, min(d + 5, obj.right))

        d, s = sim.d, sim.s
        band("#79dfc2", s - CAR_HALF_L, s + CAR_HALF_L, d - CAR_HALF_W, d + CAR_HALF_W)
        band("#193c43", s + 3, s + 10, d - CAR_HALF_W + 2, d + CAR_HALF_W - 2)
        band("#315552", s - 11, s - 6, d - CAR_HALF_W + 3, d + CAR_HALF_W - 3)
        for offset in (-CAR_HALF_W + 2, CAR_HALF_W - 4):
            band("#f8ffe8", s + CAR_HALF_L - 3, s + CAR_HALF_L, d + offset, d + offset + 2)
        screen.set_clip(None)
        self.sidebar(sim, scenario, paused)

    def sidebar(self, sim, scenario, paused):
        pg, screen = self.pg, self.screen
        left, right = FIELD + 24, WIDTH - 22
        width = right - left
        pg.draw.rect(screen, "#18252b", (FIELD, 0, WIDTH - FIELD, HEIGHT))
        pg.draw.line(screen, "#3b504e", (FIELD, 0), (FIELD, HEIGHT))
        self.text(("Ավտոպիլոտ", "Autopilot"), left, 19, 30)
        self.text(SCENE_NAMES[scenario], left, 62, 16, MUTED)

        message, color = decision_label(sim, paused)
        pg.draw.rect(screen, "#243337", (left, 100, width, 45), border_radius=6)
        pg.draw.circle(screen, color, (left + 16, 122), 4)
        self.text(message, left + 30, 109, 19, color)

        self.text(("Արագություն", "Speed"), left, 170, 14, MUTED)
        self.text(("Շրջանցված", "Passed"), left + 148, 170, 14, MUTED)
        self.text(f"{sim.speed:.0f} px/s", left, 194, 24)
        self.text(sim.passed, left + 148, 194, 24)

        progress = min(1.0, max(0.0, sim.s / sim.road.length))
        self.text(("Ճանապարհ", "Distance"), left, 246, 16)
        self.text(f"{sim.s:.0f} / {sim.road.length:.0f} px", right, 246, 14, MUTED, True)
        pg.draw.rect(screen, "#334549", (left, 276, width, 5))
        if progress > 0:
            pg.draw.rect(screen, ACCENT, (left, 276, int(progress * width), 5))
        self.text(("Քարտեզի համար", "Map seed"), left, 300, 14, MUTED)
        self.text(sim.road.seed, right, 299, 16, TEXT, True)

        for y, color, label in (
            (353, FIXED, ("Նախապես դրված", "Preset obstacle")),
            (377, RANDOM, ("Պատահական", "Random obstacle")),
            (401, ACCENT, ("Ընտրված ուղի", "Planned path")),
        ):
            pg.draw.rect(screen, color, (left, y + 8, 13, 4))
            self.text(label, left + 23, y, 14, MUTED)
        pg.draw.line(screen, "#354649", (left, 435), (right, 435))
        for i, (key, label) in enumerate((
            ("Space", ("Դադար / շարունակել", "Pause / resume")),
            ("R", ("Կրկնել այս քարտեզը", "Replay this map")),
            ("N", ("Նոր քարտեզ", "New map")),
            ("Tab", ("Փոխել սցենարը", "Change scenario")),
            ("Esc", ("Ելք", "Quit")),
        )):
            y = 450 + 26 * i
            self.text(key, left, y, 14, ACCENT)
            self.text(label, left + 63, y, 14)


def run_headless(road, scenario):
    sim = Simulation(road)
    # Bound even a broken simulation that never comes to a stop or finish.
    for _ in range(math.ceil((60 + road.length / 10) / DT)):
        sim.step(DT)
        if sim.status in ("finished", "stopped"):
            break
    print(f"seed={road.seed} scenario={scenario} status={sim.status} "
          f"s={sim.s:.1f} speed={sim.speed:.1f} passed={sim.passed}/{len(road.obstacles)}")
    return 0 if sim.status in ("finished", "stopped") else 1


def scenario_road(seed, scenario, custom):
    road = make_road(seed, scenario)
    if not custom:
        return road
    side_margin = CAR_HALF_W + CLEARANCE
    for o in custom:
        if o.s0 < CAR_HALF_L + CLEARANCE and o.right > -side_margin and o.left < side_margin:
            raise ValueError("Obstacle overlaps the car's starting clearance")
    return Road(seed, road.length, road.obstacles + tuple(custom))


def run_window(road, scenario, custom):
    import pygame

    pygame.init()
    try:
        screen = pygame.display.set_mode((WIDTH, HEIGHT))
        pygame.display.set_caption("Self-driving 2D | Road simulator")
        view = View(pygame, screen)
        clock = pygame.time.Clock()
        sim = Simulation(road)
        paused = False
        accumulator = 0.0
        while True:
            elapsed = min(clock.tick(60) / 1000, 0.25)
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return 0
                if event.type != pygame.KEYDOWN:
                    continue
                if event.key == pygame.K_ESCAPE:
                    return 0
                if event.key == pygame.K_SPACE:
                    paused = not paused
                    accumulator = elapsed = 0.0
                if event.key in (pygame.K_r, pygame.K_n, pygame.K_TAB):
                    seed = sim.road.seed
                    if event.key == pygame.K_n:
                        seed = (seed + 1 + secrets.randbelow(999_999)) % 1_000_000
                    if event.key == pygame.K_TAB:
                        scenario = SCENARIOS[(SCENARIOS.index(scenario) + 1) % len(SCENARIOS)]
                    sim = Simulation(scenario_road(seed, scenario, custom))
                    paused = False
                    accumulator = elapsed = 0.0
            if not paused and sim.status not in ("finished", "stopped"):
                accumulator += elapsed
                while accumulator >= DT:
                    sim.step(DT)
                    accumulator -= DT
            view.draw(sim, scenario, paused)
            pygame.display.flip()
    finally:
        pygame.quit()


def main():
    parser = argparse.ArgumentParser(description="Drive a seeded 2D obstacle course.")
    parser.add_argument("--seed", type=int, help="Map number for exact replay")
    parser.add_argument("--scenario", choices=SCENARIOS, default="mixed")
    parser.add_argument("--obstacle", type=float, nargs=4, action="append", default=[],
                        metavar=("S0", "S1", "LEFT", "RIGHT"),
                        help="Add a fixed barrier in road coordinates (pixels); repeat to add more")
    parser.add_argument("--headless", action="store_true", help="Run the same simulation without a window")
    args = parser.parse_args()
    seed = args.seed if args.seed is not None else secrets.randbelow(1_000_000)
    try:
        custom = [Obstacle(*bounds) for bounds in args.obstacle]
        road = scenario_road(seed, args.scenario, custom)
    except ValueError as error:
        parser.error(str(error))
    if args.headless:
        return run_headless(road, args.scenario)
    return run_window(road, args.scenario, custom)


if __name__ == "__main__":
    raise SystemExit(main())
