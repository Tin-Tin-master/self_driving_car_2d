
"""Առաջադրանք 1․ Ստիպիր մեքենային ինքնուրույն վարել — մեկնարկային կոդ։

Աղբյուր՝ առաջադրանքի հայերեն տարբերակի PDF էջեր 8–11։
Վերականգնված է PDF-ի տողադարձերից. TODO մասերը պահպանված են։

Գործարկիր՝ python3 main.py
Ստեղներ՝ ձախ/աջ սլաքներ = ղեկ, A = ինքնավար ռեժիմի միացում/անջատում,
R = սկզբնական վիճակի վերականգնում, Esc = ելք։
"""

import math
import pygame
from line_entry import LineEntryController


# ---------------- Կարգավորումներ ----------------
WIDTH, HEIGHT = 900, 600
BG_COLOR = (235, 235, 225)     # բաց գույնի հատակ
LINE_COLOR = (40, 40, 40)     # մուգ գիծը, որին մեքենան պետք է հետևի
CAR_COLOR = (220, 60, 50)
SENSOR_COLOR = (0, 120, 255)
FPS = 60                     # ցիկլը կրկնվում է վայրկյանում 60 անգամ
TURN_RATE = 4.0               # մեկ կադրում շրջման աստիճանները՝ լրիվ ղեկի դեպքում
START = (450, 115, 0)         # x, y, ուղղություն (աստիճաններ, 0 = դեպի աջ)


class Car:
    def __init__(self, x, y, heading):
        self.line_entry = LineEntryController()
        self.x = x
        self.y = y
        self.heading = heading  # 0 = աջ, 90 = ներքև. էկրանի y-ը աճում է ներքև
        self.speed = 2.0        # պիքսելներ՝ մեկ կադրում

    def move(self, steer):
        steer = max(-1.0, min(1.0, steer))
        self.heading += steer * TURN_RATE
        rad = math.radians(self.heading)
        self.x += math.cos(rad) * self.speed
        self.y += math.sin(rad) * self.speed
        pass

    def draw(self, screen):
        rad = math.radians(self.heading)
        nose = (self.x + math.cos(rad) * 14, self.y + math.sin(rad) * 14)
        left = (self.x + math.cos(rad + 2.5) * 10, self.y + math.sin(rad + 2.5) * 10)
        right = (self.x + math.cos(rad - 2.5) * 10, self.y + math.sin(rad - 2.5) * 10)
        pygame.draw.polygon(screen, CAR_COLOR, [nose, left, right])


def make_track():
    """Ուղեգիծը նկարիր առանձին մակերեսի վրա, որ տվիչները կարողանան կարդալ այն։"""
    track = pygame.Surface((WIDTH, HEIGHT))
    track.fill(BG_COLOR)
    pygame.draw.ellipse(track, LINE_COLOR, (100, 100, 700, 400), 30)
    return track


# ---------------- ՏՎՅԱԼՆԵՐԻ ՀԱՎԱՔՈՒՄ ----------------
SENSOR_ANGLES = (-30, 30)
SENSOR_DISTANCE = 25


def sensor_points(car):
    points = []
    for angle in SENSOR_ANGLES:
        rad = math.radians(car.heading + angle)
        x = car.x + math.cos(rad) * SENSOR_DISTANCE
        y = car.y + math.sin(rad) * SENSOR_DISTANCE
        points.append((x, y))
    return points

PROBE_OFFSETS = ((-8, 0), (8, 0), (0, -8), (0, 8))
PIXEL_NEIGHBORS = ((-1, 0), (1, 0), (0, -1), (0, 1))
LINE_SPAN = 32


def dark_run_offsets(track, x, y, dx, dy):
    """Գտիր տվիչի կետով անցնող մուգ շարքի երկու ծայրերը։"""
    low = high = 0
    while on_line(track, x + (low - 1) * dx, y + (low - 1) * dy):
        low -= 1
    while on_line(track, x + (high + 1) * dx, y + (high + 1) * dy):
        high += 1
    return low, high


def is_isolated_solid_square(track, left, top, size):
    right = left + size - 1
    bottom = top + size - 1
    if not all(on_line(track, x, y) for x in (left, right) for y in (top, bottom)):
        return False
    # Մեկ մուգ հարևանն էլ բավական է, որ քառակուսին միացած լինի գծին։
    for x in range(left, right + 1):
        if on_line(track, x, top - 1) or on_line(track, x, bottom + 1):
            return False
    for y in range(top, bottom + 1):
        if on_line(track, left - 1, y) or on_line(track, right + 1, y):
            return False
    return all(on_line(track, x, y)
               for y in range(top, bottom + 1)
               for x in range(left, right + 1))


def has_line_shape(track, x, y):
    """Չափիր հարակից մուգ պիքսելների խմբի լայնությունն ու բարձրությունը։"""
    x0, x1 = dark_run_offsets(track, x, y, 1, 0)
    y0, y1 = dark_run_offsets(track, x, y, 0, 1)
    width, height = x1 - x0 + 1, y1 - y0 + 1
    if max(width, height) >= LINE_SPAN:
        return width != height or not is_isolated_solid_square(track, x + x0, y + y0, width)

    left = right = x
    top = bottom = y
    pending = [(x, y)]
    visited = {(x, y)}

    while pending:
        px, py = pending.pop()
        left, right = min(left, px), max(right, px)
        top, bottom = min(top, py), max(bottom, py)
        width, height = right - left + 1, bottom - top + 1
        if max(width, height) >= LINE_SPAN:
            return True
        for dx, dy in PIXEL_NEIGHBORS:
            point = (px + dx, py + dy)
            if point not in visited:
                visited.add(point)
                if on_line(track, *point):
                    pending.append(point)

    # Կարճ գծի ծայրը կարող է պատկանել երկարավուն, մեկուսացված հատվածի։
    short_side, long_side = sorted((width, height))
    return long_side >= 9 and long_side >= 2 * short_side


def probe_sees_line(track, x, y):
    if not on_line(track, x, y):
        return False
    if not any(on_line(track, x + dx, y + dy) for dx, dy in PROBE_OFFSETS):
        return False
    return has_line_shape(track, int(x), int(y))


def read_sensors(car, track):
    """Յուրաքանչյուր տվիչի համար վերադարձրու True/False՝ այն մուգ գծի՞ վրա է։"""
    # TODO Step 8
    return [probe_sees_line(track, x, y) for x, y in sensor_points(car)]


# ---------------- ՄՏԱԾՈՒՄ ----------------
def brain(readings, previous_steer):
    left, right = readings

    if left and right:
        return 0.0
    if left:
        return -1.0
    if right:
        return 1.0
    return previous_steer


# ---------------- Ձեռքով վարում ----------------
def keyboard_steer():
    keys = pygame.key.get_pressed()
    if keys[pygame.K_LEFT]:
        return -1.0
    if keys[pygame.K_RIGHT]:
        return 1.0
    return 0.0


def on_line(track, x, y):
    """True, եթե (x, y) կետը պատուհանի ներսում է և մուգ գծի վրա։"""
    if not (0 <= x < WIDTH and 0 <= y < HEIGHT):
        return False
    r, g, b, _ = track.get_at((int(x), int(y)))
    return r + g + b < 300


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Self-driving 2D car")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont(None, 26)
    track = make_track()
    car = Car(*START)
    autopilot = False
    frames_off_line = 0
    steer = 0.0

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_a:
                    autopilot = not autopilot
                elif event.key == pygame.K_UP:
                    car.speed += 0.5
                elif event.key == pygame.K_DOWN:
                    car.speed = max(0.0, car.speed - 0.5)
                elif event.key == pygame.K_r:
                    car = Car(*START)
                    frames_off_line = 0
        readings = read_sensors(car, track)                        # SENSE
        steer = brain(readings, steer) if autopilot else keyboard_steer() # THINK
        steer = car.line_entry.drive(car, track, readings, steer, autopilot, on_line)  # ACT

        if not on_line(track, car.x, car.y):
            frames_off_line += 1

        screen.blit(track, (0, 0))
        car.draw(screen)
        for sx, sy in sensor_points(car):
            pygame.draw.circle(screen, SENSOR_COLOR, (int(sx), int(sy)), 4)
        mode = "AUTOPILOT" if autopilot else "MANUAL"
        text = f"{mode}   steer {steer:+.2f}   frames off line: {frames_off_line}"
        screen.blit(font.render(text, True, (20, 20, 20)), (12, 12))
        screen.blit(
            font.render("[A] autopilot   [R] reset   [Esc] quit", True, (90, 90, 90)),
            (12, 36),
        )
        if car.line_entry.message:
            message = font.render(car.line_entry.message, True, (155, 45, 20))
            screen.blit(message, (12, HEIGHT - 34))
        pygame.display.flip()
        clock.tick(FPS)

    pygame.quit()


if __name__ == "__main__":
    main()
