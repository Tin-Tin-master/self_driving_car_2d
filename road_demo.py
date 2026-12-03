"""Seeded obstacle course. Run python3 road_demo.py --help for replay options."""
import argparse
from functools import lru_cache
import math
import secrets

from road_atlas import ACCENT, FIXED, RANDOM, RoadAtlas
from route_sim import (
    CAR_HALF_L, CAR_HALF_W, CLEARANCE, LOOKAHEAD, SCENARIOS,
    Obstacle, Road, Simulation, make_road,
)

WIDTH, HEIGHT = 1160, 760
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
PAPER = "#f4f1e7"
INK = "#20332e"
MUTED = "#455e52"
RULE = "#cbd1bf"
LIME = "#cced78"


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
    """Draw in roadbook coordinates and fit that page to the display surface."""

    def __init__(self, pg, screen):
        self.pg = pg
        self.screen = screen
        self.atlas = RoadAtlas(pg)
        self.overview = pg.Rect(28, 114, 1104, 228)
        self.follow = pg.Rect(28, 397, 710, 282)
        self.page = screen
        self.logical_page = None
        self.scaled_page = None

        regular = bold = None
        self.lang = 1
        for family in ("dejavusans", "notosansarmenian", "freesans", "unifont"):
            candidate = pg.font.match_font(family)
            if candidate and all(pg.font.Font(candidate, 17).metrics("ԱՃր0Nm")):
                regular = candidate
                bold = pg.font.match_font(family, bold=True)
                self.lang = 0
                break
        self.fonts = {}
        for size, heavy in ((15, False), (15, True), (17, False), (17, True),
                            (20, True), (24, True), (33, True), (35, True)):
            font = pg.font.Font((bold or regular) if heavy else regular, size)
            if heavy and bold in (None, regular):
                font.set_bold(True)
            self.fonts[size, heavy] = font
        self.text_image = lru_cache(maxsize=160)(self._text_image)

    def _text_image(self, value, size, heavy, color):
        return self.fonts[size, heavy].render(value, True, color)

    def text(self, value, x, y, size=15, color=INK, heavy=False, right=False):
        if isinstance(value, tuple):
            value = value[self.lang]
        image = self.text_image(str(value), size, heavy, color)
        left = x - image.get_width() if right else x
        self.page.blit(image, (left, y))
        return image.get_width()

    def header(self, sim, scenario):
        pg, page = self.pg, self.page
        pg.draw.rect(page, LIME, (28, 18, 49, 49), border_radius=11)
        # A winding road with its start and finish.
        pg.draw.lines(page, INK, False, [(40, 54), (45, 44), (56, 44), (63, 31)], 4)
        pg.draw.circle(page, INK, (40, 54), 3)
        pg.draw.circle(page, INK, (63, 31), 3)
        self.text(("Երթուղու քարտեզ", "Route map"), 91, 16, 35, INK, True)

        seed = str(sim.road.seed)
        seed_width = self.text_image(seed, 17, True, INK).get_width()
        # Very long user-supplied seeds remain legible without hiding the scenario.
        if seed_width > 175:
            seed = seed[:7] + "…" + seed[-8:]
            seed_width = self.text_image(seed, 17, True, INK).get_width()
        chip_left = WIDTH - 28 - seed_width - 24
        pg.draw.rect(page, "#dee5d0", (chip_left, 25, seed_width + 24, 34), border_radius=7)
        self.text(seed, chip_left + 12, 30, 17, INK, True)
        label_width = self.text(("Քարտեզ", "Seed"), chip_left - 11, 31, 15, MUTED, right=True)
        divider = chip_left - 27 - label_width
        pg.draw.line(page, RULE, (divider, 30), (divider, 54))
        self.text(SCENE_NAMES[scenario], divider - 18, 30, 17, INK, True, right=True)
        pg.draw.line(page, RULE, (28, 81), (WIDTH - 28, 81))

        # Read this overview from left to right.
        pg.draw.circle(page, "#49755e", (34, 99), 5)
        self.text(("Մեկնարկ", "Start"), 47, 88, 15, MUTED, True)
        self.text(("Վերջնագիծ", "Finish"), WIDTH - 51, 88, 15, MUTED, True, right=True)
        for row in range(2):
            for col in range(3):
                color = INK if (row + col) % 2 == 0 else "#cbd0ba"
                pg.draw.rect(page, color, (WIDTH - 45 + col * 5, 94 + row * 5, 5, 5))

    def telemetry(self, sim, paused):
        pg, page = self.pg, self.page
        left, right = 761, WIDTH - 28
        x = left + 22
        pg.draw.rect(page, "#192d2b", (left, 360, right - left, 347), border_radius=12)
        self.text(("Ավտոպիլոտ", "Autopilot"), x, 378, 17, "#c1d5cb", True)
        message, color = decision_label(sim, paused)
        pg.draw.circle(page, color, (x + 5, 433), 5)
        self.text(message, x + 21, 414, 24, "#f4f5e8", True)
        pg.draw.line(page, "#3a4d48", (x, 463), (right - 22, 463))

        mid = left + 194
        self.text(("Արագություն", "Speed"), x, 482, 15, "#b8cbc3")
        self.text(("Շրջանցված", "Passed"), mid, 482, 15, "#b8cbc3")
        num_width = self.text(f"{sim.speed:.0f}", x, 506, 33, "#f3f5e6", True)
        self.text(("px/վ", "px/s"), x + num_width + 6, 525, 15, "#b8cbc3")
        num_width = self.text(sim.passed, mid, 506, 33, "#f3f5e6", True)
        self.text(f"/ {len(sim.road.obstacles)}", mid + num_width + 8, 525, 15, "#b8cbc3")
        pg.draw.line(page, "#3a4d48", (x, 566), (right - 22, 566))

        progress = min(1, max(0, sim.s / sim.road.length))
        self.text(("Անցած ուղի", "Distance"), x, 588, 17, "#f4f5e8", True)
        self.text(f"{100 * progress:.0f}%", right - 22, 587, 17, LIME, True, right=True)
        bar = pg.Rect(x, 627, right - 22 - x, 6)
        pg.draw.rect(page, "#405551", bar, border_radius=3)
        if progress:
            pg.draw.rect(page, LIME, (x, bar.y, max(1, round(bar.width * progress)), 6), border_radius=3)
        self.text(f"{sim.s:.0f}  /  {sim.road.length:.0f} px", x, 651, 17, "#c1d5cb")

    def legend(self):
        pg, page = self.pg, self.page
        x = 29
        items = (
            (FIXED, ("Նախապես դրված", "Preset obstacle")),
            (RANDOM, ("Պատահական", "Random obstacle")),
            (ACCENT, ("Ընտրված ուղի", "Planned path")),
        )
        for color, label in items:
            pg.draw.rect(page, "#374b45", (x, 695, 17, 7), border_radius=2)
            pg.draw.rect(page, color, (x + 1, 696, 15, 5), border_radius=2)
            width = self.text(label, x + 24, 686, 15, MUTED)
            x += width + 52

    def footer(self):
        pg, page = self.pg, self.page
        pg.draw.line(page, RULE, (28, 718), (WIDTH - 28, 718))
        controls = (
            (28, "Space", ("Դադար / շարունակել", "Pause / resume")),
            (286, "R", ("Կրկնել քարտեզը", "Replay map")),
            (519, "N", ("Նոր քարտեզ", "New map")),
            (705, "Tab", ("Փոխել սցենարը", "Change scenario")),
            (1011, "Esc", ("Ելք", "Quit")),
        )
        for x, key, label in controls:
            key_width = self.text_image(key, 15, True, INK).get_width() + 16
            pg.draw.rect(page, "#e2e2d6", (x, 727, key_width, 24), border_radius=5)
            self.text(key, x + 8, 729, 15, INK, True)
            self.text(label, x + key_width + 9, 729, 15, MUTED)

    def draw(self, sim, scenario, paused):
        width, height = self.screen.get_size()
        if width <= 0 or height <= 0:
            return
        if (width, height) == (WIDTH, HEIGHT):
            self.page = self.screen
        else:
            if self.logical_page is None:
                self.logical_page = self.pg.Surface((WIDTH, HEIGHT))
            self.page = self.logical_page
        self.page.fill(PAPER)
        self.header(sim, scenario)
        self.atlas.draw_overview(self.page, self.overview, sim)
        self.text(("Մոտիկ տեսք", "Follow view"), 28, 359, 24, INK, True)
        sensor_range = (f"Առջևի տեսադաշտ՝ {LOOKAHEAD} px", f"Forward range: {LOOKAHEAD} px")
        self.text(sensor_range, self.follow.right, 367, 15, MUTED, right=True)
        self.atlas.draw_follow(self.page, self.follow, sim)
        self.telemetry(sim, paused)
        self.legend()
        self.footer()

        if self.page is not self.screen:
            factor = min(width / WIDTH, height / HEIGHT)
            fit = (max(1, round(WIDTH * factor)), max(1, round(HEIGHT * factor)))
            if self.scaled_page is None or self.scaled_page.get_size() != fit:
                self.scaled_page = self.pg.transform.smoothscale(self.page, fit)
            else:
                self.pg.transform.smoothscale(self.page, fit, self.scaled_page)
            self.screen.fill("#24342f")
            self.screen.blit(self.scaled_page, ((width - fit[0]) // 2, (height - fit[1]) // 2))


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
        desktop_w, desktop_h = pygame.display.get_desktop_sizes()[0]
        factor = min(1.0, desktop_w * 0.96 / WIDTH, desktop_h * 0.92 / HEIGHT)
        initial = (max(1, int(WIDTH * factor)), max(1, int(HEIGHT * factor)))
        screen = pygame.display.set_mode(initial, pygame.RESIZABLE)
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
                if event.type == pygame.VIDEORESIZE:
                    view.screen = pygame.display.get_surface()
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
    import sys

    if "--city" in sys.argv[1:]:
        from city_demo import main as city_main
        return city_main([arg for arg in sys.argv[1:] if arg != "--city"])
    parser = argparse.ArgumentParser(
        description="Drive a seeded 2D obstacle course.",
        epilog="For an urban trip with signals, traffic and pedestrians, use --city --help.",
    )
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
