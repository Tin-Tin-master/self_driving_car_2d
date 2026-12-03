"""Armenian/English dashboard for a trip across the city."""
from functools import lru_cache

from city_art import CityArt


WIDTH, HEIGHT = 1240, 770
PORTRAIT = (786, 848)
BACK = "#101a22"
PANEL = "#182832"
MAP_LINE = "#354b53"
TYPE = "#f0f1e6"
SOFT = "#b2c4c5"
DIM = "#91a9ad"
MINT = "#70e8ca"
LIME = "#c2ee86"
GOLD = "#f5c875"
CORAL = "#fa9c81"

SCENES = {
    "mixed": ("Խառը երթևեկություն", "Mixed traffic"),
    "clear": ("Ազատ երթուղի", "Clear route"),
    "collapse": ("Շենքի փլուզում", "Building collapse"),
    "pedestrian": ("Հետիոտն", "Pedestrian"),
    "traffic": ("Մեքենաներ", "Traffic"),
    "animal": ("Կենդանի", "Animal"),
}
STATES = {
    "driving": (("Ընթանում է", "Driving"), MINT),
    "signal": (("Սպասում է լուսացույցին", "Waiting at the light"), GOLD),
    "traffic": (("Զիջում է մեքենային", "Yielding to traffic"), GOLD),
    "pedestrian": (("Զիջում է հետիոտնին", "Yielding to a pedestrian"), GOLD),
    "animal": (("Սպասում է կենդանուն", "Waiting for an animal"), GOLD),
    "rerouting": (("Փոխում է երթուղին", "Rerouting"), CORAL),
    "no_route": (("Անցանելի ուղի չկա", "No open route"), CORAL),
    "arrived": (("Հասել է B կետին", "Arrived at B"), LIME),
    "paused": (("Դադար", "Paused"), SOFT),
}
EVENTS = {
    "start": ("Երթի մեկնարկ", "Trip started"),
    "red_light": ("Լուսացույցը փակ է", "Stop signal"),
    "green_light": ("Կանաչ ազդանշան", "Green light"),
    "traffic": ("Մեքենա՝ ճանապարհին", "Vehicle ahead"),
    "pedestrian": ("Հետիոտնը հատում է փողոցը", "Pedestrian crossing"),
    "animal": ("Կենդանի՝ փողոցում", "Animal in the street"),
    "collapse": ("Փլատակներ՝ փողոցում", "Debris in the street"),
    "rerouted": ("Նոր երթուղին ընտրված է", "New route chosen"),
    "resumed": ("Երթը շարունակվում է", "Trip resumed"),
    "no_route": ("Երթուղին փակ է", "No open route"),
    "arrived": ("Ժամանում B կետ", "Arrived at B"),
}


def clock_text(seconds):
    minutes, seconds = divmod(int(seconds), 60)
    return f"{minutes:02d}:{seconds:02d}"


class CityView:
    def __init__(self, pg, screen):
        self.pg = pg
        self.screen = screen
        self.art = CityArt(pg)
        self.logical = None
        self.buffer = None
        self.page = screen
        self.fonts = {}
        self.lang = 1
        self.regular = self.bold = None
        for family in ("dejavusans", "notosansarmenian", "freesans", "unifont"):
            regular = pg.font.match_font(family)
            if regular and all(pg.font.Font(regular, 18).metrics("Երթուղի0")):
                self.regular = regular
                self.bold = pg.font.match_font(family, bold=True)
                self.lang = 0
                break
        self.raster_text = lru_cache(maxsize=230)(self._raster_text)

    def _raster_text(self, value, size, color, bold):
        key = size, bold
        if key not in self.fonts:
            font = self.pg.font.Font((self.bold or self.regular) if bold else self.regular, size)
            if bold and self.bold in (None, self.regular):
                font.set_bold(True)
            self.fonts[key] = font
        return self.fonts[key].render(value, True, color)

    def text(self, value, x, y, size=16, color=TYPE, bold=False, right=False):
        value = value[self.lang] if isinstance(value, tuple) else str(value)
        img = self.raster_text(value, size, color, bold)
        self.page.blit(img, (x - img.get_width() if right else x, y))
        return img.get_width()

    def box(self, x, y, w, h, color, radius=0, stroke=0):
        self.pg.draw.rect(self.page, color, (x, y, w, h), stroke, border_radius=radius)

    def line(self, color, start, end, width=1):
        self.pg.draw.line(self.page, color, start, end, width)

    def dot(self, color, x, y, radius):
        self.pg.draw.circle(self.page, color, (x, y), radius)

    def header(self, sim, width, compact):
        x = 19 if compact else 24
        self.box(x, 15, 48, 48, LIME, 10)
        # The point-to-point route is also the mark on the title bar.
        route = [(x + 12, 49), (x + 12, 35), (x + 25, 35), (x + 25, 28), (x + 36, 28)]
        self.pg.draw.lines(self.page, BACK, False, route, 4)
        self.dot(BACK, x + 12, 49, 4)
        self.dot(BACK, x + 36, 28, 4)
        self.text(("Քաղաքային երթ", "City drive"), x + 62, 19 if compact else 15, 27 if compact else 32, TYPE, True)

        seed = str(sim.city.seed)
        digits = 3 if compact else 5
        if len(seed) > 2 * digits + 2:
            seed = seed[:digits] + "…" + seed[-digits - 1:]
        seed_width = self.raster_text(seed, 17, TYPE, True).get_width()
        right = width - x
        chip_left = right - seed_width - 20
        self.box(chip_left, 24, right - chip_left, 29, "#30434a", 6)
        self.text(seed, chip_left + 10, 27, 17, TYPE, True)
        length = self.text(("Քաղաք", "City"), chip_left - 8, 28, 15, SOFT, right=True)
        divider = chip_left - length - 22
        self.line(MAP_LINE, (divider, 28), (divider, 50))
        self.text(SCENES[sim.scenario], divider - 15, 27, 15 if compact else 17, TYPE, True, True)
        self.line(MAP_LINE, (x, 77), (right, 77))

    def badge(self, letter, x, y, bg):
        self.box(x, y, 21, 21, bg, 5)
        self.text(letter, x + 5, y + 1, 15, BACK, True)

    def overview(self, sim, rect):
        x, y, w, h = rect
        self.box(x, y, w, h, PANEL, 9)
        self.badge("A", x + 14, y + 10, MINT)
        start_w = self.text(("Մեկնարկ", "Start"), x + 43, y + 9, 16, TYPE, True)
        j = x + 53 + start_w
        self.line(DIM, (j, y + 20), (j + 20, y + 20))
        self.line(DIM, (j + 16, y + 16), (j + 20, y + 20))
        self.line(DIM, (j + 16, y + 24), (j + 20, y + 20))
        self.badge("B", j + 30, y + 10, GOLD)
        self.text(("Նպատակակետ", "Destination"), j + 58, y + 9, 16, TYPE, True)
        length = f"{sim.initial_length:,.0f}".replace(",", " ")
        self.text((f"Սկզբնական ուղի՝ {length} px", f"Initial route  {length} px"),
                  x + w - 14, y + 10, 15, SOFT, right=True)
        viewport = self.pg.Rect(x + 1, y + 41, w - 2, h - 82)
        self.art.draw_overview(self.page, viewport, sim)
        self.box(*viewport, MAP_LINE, stroke=1)

        # These marks match the route and closure on the map itself.
        j = x + 16
        baseline = y + h - 20
        self.line(MINT, (j, baseline), (j + 21, baseline), 3)
        j += 29 + self.text(("Երթուղի", "Route"), j + 29, baseline - 10, 15, SOFT) + 27
        self.box(j, baseline - 3, 16, 7, MINT, 3)
        self.dot(TYPE, j + 12, baseline, 2)
        j += 24 + self.text(("Մեր մեքենան", "Our car"), j + 24, baseline - 10, 15, SOFT) + 27
        self.line(CORAL, (j + 1, baseline - 5), (j + 12, baseline + 5), 2)
        self.line(CORAL, (j + 12, baseline - 5), (j + 1, baseline + 5), 2)
        self.text(("Փակ փողոց", "Closed street"), j + 21, baseline - 10, 15, SOFT)

    def street(self, sim, rect):
        x, y, w, h = rect
        self.box(x, y, w, h, PANEL, 9)
        self.text(("Մեքենայի շուրջը", "Street view"), x + 15, y + 8, 18, TYPE, True)
        self.text(clock_text(sim.time), x + w - 14, y + 10, 16, SOFT, right=True)
        viewport = self.pg.Rect(x + 1, y + 40, w - 2, h - 41)
        self.art.draw_close(self.page, viewport, sim)
        self.box(*viewport, MAP_LINE, stroke=1)

    def telemetry(self, sim, paused, rect, compact):
        x, y, w, h = rect
        self.box(x, y, w, h, PANEL, 9)
        label, color = STATES["paused" if paused else sim.state]
        if not paused and sim.state == "signal" and sim.speed > 0.1:
            label = ("Կանգ՝ լուսացույցի մոտ", "Stopping for the light")
        self.text(("Ավտոպիլոտ", "Autopilot"), x + 15, y + 10, 15, SOFT)
        self.dot(color, x + 21, y + 52, 5)
        self.text(label, x + 36, y + 35, 22, TYPE, True)
        split = y + (78 if compact else 92)
        self.line(MAP_LINE, (x + 15, split), (x + w - 15, split))
        left = x + 15
        mid = x + w // 2
        self.text(("Արագություն", "Speed"), left, split + 11, 15, SOFT)
        self.text(("Մնաց մինչև B", "Left to B"), mid, split + 11, 15, SOFT)
        val = self.text(round(sim.speed), left, split + 32, 25, TYPE, True)
        self.text(("px/վ", "px/s"), left + val + 4, split + 41, 14, DIM)
        if sim.state == "no_route":
            self.text("—", mid, split + 32, 25, TYPE, True)
        else:
            val = self.text(round(sim.remaining), mid, split + 32, 25, TYPE, True)
            self.text("px", mid + val + 4, split + 41, 14, DIM)
        if compact:
            return

        split += 78
        self.line(MAP_LINE, (left, split), (x + w - 15, split))
        self.text(("Վերջին դեպքերը", "Recent events"), left, split + 13, 15, SOFT, True)
        row_y = split + 44
        for time, key in reversed(sim.events[-3:]):
            self.text(clock_text(time), left, row_y, 14, DIM)
            self.text(EVENTS[key], left + 59, row_y - 1, 15, TYPE)
            row_y += 26

    def control(self, x, y, key, label):
        w = self.raster_text(key, 14, TYPE, True).get_width() + 13
        self.box(x, y, w, 24, "#2b3e47", 5)
        self.text(key, x + 7, y + 3, 14, TYPE, True)
        return w + 6 + self.text(label, x + w + 6, y + 2, 15, SOFT)

    def footer(self, width, height, compact, rate):
        y = height - (69 if compact else 52)
        self.line(MAP_LINE, (21, y), (width - 21, y))
        items = (
            ("Space", ("Դադար", "Pause")),
            ("R", ("Կրկնել երթը", "Replay trip")),
            ("N", ("Նոր քաղաք", "New city")),
            ("Tab", ("Փոխել սցենարը", "Change scenario")),
            ("−/+", (f"Տեմպ՝ {rate:g}×", f"Rate {rate:g}×")),
            ("Esc", ("Ելք", "Exit")),
        )
        if compact:
            columns = (21, width // 3 + 7, 2 * width // 3)
            for i, item in enumerate(items):
                self.control(columns[i % 3], y + 8 + (i // 3) * 29, *item)
        else:
            columns = (24, 213, 413, 611, 868, 1118)
            for col, item in zip(columns, items):
                self.control(col, y + 13, *item)

    def draw(self, sim, paused=False, rate=1):
        sw, sh = self.screen.get_size()
        if sw <= 0 or sh <= 0:
            return
        compact = sw / sh < 1.3
        size = PORTRAIT if compact else (WIDTH, HEIGHT)
        if (sw, sh) == size:
            self.page = self.screen
        else:
            if self.logical is None or self.logical.get_size() != size:
                self.logical = self.pg.Surface(size)
            self.page = self.logical
        width, height = size
        self.page.fill(BACK)
        self.header(sim, width, compact)
        if compact:
            self.overview(sim, (18, 90, 750, 482))
            self.street(sim, (18, 585, 357, 178))
            self.telemetry(sim, paused, (387, 585, 381, 178), True)
        else:
            self.overview(sim, (23, 94, 838, 607))
            self.street(sim, (879, 94, 338, 272))
            self.telemetry(sim, paused, (879, 380, 338, 321), False)
        self.footer(width, height, compact, rate)

        if self.page is not self.screen:
            factor = min(sw / width, sh / height)
            size = max(1, round(width * factor)), max(1, round(height * factor))
            if self.buffer is None or self.buffer.get_size() != size:
                self.buffer = self.pg.transform.smoothscale(self.page, size)
            else:
                self.pg.transform.smoothscale(self.page, size, self.buffer)
            self.screen.fill(BACK)
            self.screen.blit(self.buffer, ((sw - size[0]) // 2, (sh - size[1]) // 2))
