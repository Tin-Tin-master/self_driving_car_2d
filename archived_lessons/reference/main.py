"""Բացատրված ուսումնական օրինակ՝ NixOS/Pygame-ի համար։

Սա ԱԲ օգնությամբ կազմված հղումային իրականացում է, ոչ քո հեղինակած աշխատանքը։
Մեկնարկային կառուցվածքի աղբյուրը՝ առաջադրանքի PDF, էջեր 8–11։
Սովորիր գործառույթները և պահպանիր առաջադրանքի ինքնուրույն աշխատանքի կանոնը։
"""

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import math
import os
from pathlib import Path
import time

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame

WIDTH, HEIGHT = 900, 600
BG_COLOR = (235, 235, 225)
LINE_COLOR = (40, 40, 40)
CAR_COLOR = (220, 60, 50)
FPS = 60
TURN_RATE = 4.0                     # աստիճան / կադր՝ լրիվ ղեկի դեպքում
START = (450, 115, 0)
SENSOR_ANGLES = (-40, -20, 0, 20, 40)
SENSOR_DISTANCE = 25.0
LOST_LIMIT = 30


@dataclass
class Car:
    x: float = START[0]
    y: float = START[1]
    heading: float = START[2]
    speed: float = 2.0              # պիքսել / կադր, ոչ մետր / վայրկյան

    def move(self, steer, turn_rate=TURN_RATE):
        steer = max(-1.0, min(1.0, steer))
        self.heading = (self.heading + steer * turn_rate) % 360
        rad = math.radians(self.heading)
        self.x += math.cos(rad) * self.speed
        self.y += math.sin(rad) * self.speed

    def draw(self, screen):
        rad = math.radians(self.heading)
        points = [(self.x + math.cos(rad) * 14, self.y + math.sin(rad) * 14)]
        for offset in (2.5, -2.5):
            points.append((self.x + math.cos(rad + offset) * 10,
                           self.y + math.sin(rad + offset) * 10))
        pygame.draw.polygon(screen, CAR_COLOR, points)


def make_track():
    track = pygame.Surface((WIDTH, HEIGHT))
    track.fill(BG_COLOR)
    pygame.draw.ellipse(track, LINE_COLOR, (100, 100, 700, 400), 30)
    return track


def on_line(track, x, y):
    # Նախ ստուգել իրական կոորդինատը. int(-0.5)-ը նույնպես 0 է։
    if not (0 <= x < track.get_width() and 0 <= y < track.get_height()):
        return False
    r, g, b, _ = track.get_at((int(x), int(y)))
    return r + g + b < 300          # մուգ գծի գումարը ՓՈՔՐ է


def sensor_points(car, angles=SENSOR_ANGLES, distance=SENSOR_DISTANCE):
    points = []
    for angle in angles:
        rad = math.radians(car.heading + angle)
        points.append((car.x + math.cos(rad) * distance,
                       car.y + math.sin(rad) * distance))
    return points


def read_sensors(car, track, angles=SENSOR_ANGLES, distance=SENSOR_DISTANCE):
    return [on_line(track, x, y) for x, y in sensor_points(car, angles, distance)]


def brain(readings, previous=0.0, mode="p", angles=SENSOR_ANGLES, kp=0.03):
    """Ընթերցումներից ստանալ հրամանը. շարժիչի սահմանափակումը Car.move-ում է։"""
    if len(readings) != len(angles) or not readings:
        raise ValueError("Sensor readings and angles must have equal nonzero lengths")
    if mode == "bang":
        left, right = readings[0], readings[-1]
        if left and right:
            return 0.0
        if left:
            return -1.0
        if right:
            return 1.0
        return previous
    if mode != "p":
        raise ValueError("Unknown controller")
    seen_angles = [angle for angle, sees_line in zip(angles, readings) if sees_line]
    if not seen_angles:
        return previous
    error = sum(seen_angles) / len(seen_angles)  # աստիճաններ, ոչ կողային հեռավորություն
    return kp * error


@dataclass
class Config:
    mode: str = "p"
    kp: float = 0.03
    speed: float = 2.0
    turn_rate: float = TURN_RATE
    distance: float = SENSOR_DISTANCE
    angles: tuple | None = None

    def sensor_angles(self):
        if self.angles is not None:
            return self.angles
        return (-30, 30) if self.mode == "bang" else SENSOR_ANGLES


class Simulator:
    def __init__(self, config):
        self.config = config
        self.track = make_track()
        self.autopilot = False
        self.reset()

    def reset(self):
        self.car = Car(*START, speed=self.config.speed)
        self.frames = self.frames_off_line = self.lost_frames = self.laps = 0
        self.wobble = self.prev_steer = self.last_steer = self.steer = 0.0
        self.stopped = False
        self.readings = read_sensors(self.car, self.track,
                                     self.config.sensor_angles(), self.config.distance)
        self.next_gate = 0
        self.previous_x = self.car.x
        self.lap_times = []
        self.last_lap_frame = 0
        self.modes_used = set()
        self.speeds_used = set()
        self.started_at = time.perf_counter()

    def set_autopilot(self, enabled):
        self.autopilot = enabled
        self.lost_frames = 0          # ձեռքով կորած կադրերը չեն փոխանցվում ավտոմատին
        self.last_steer = 0.0

    def _count_lap(self):
        x, y = self.car.x, self.car.y
        # Հերթով՝ աջ, ներքև, ձախ, վերև. մեկնարկում տատանվելը շրջան չի հաշվում։
        gates = (x > 700 and 260 < y < 340,
                 400 < x < 500 and y > 430,
                 x < 200 and 260 < y < 340,
                 self.previous_x < START[0] <= x and y < 150)
        if gates[self.next_gate]:
            self.next_gate += 1
            if self.next_gate == 4:
                self.laps += 1
                self.lap_times.append((self.frames - self.last_lap_frame) / FPS)
                self.last_lap_frame = self.frames
                self.next_gate = 0
        self.previous_x = x

    def step(self, manual_steer=0.0):
        self.modes_used.add(self.config.mode if self.autopilot else "manual")
        self.speeds_used.add(self.car.speed)
        angles = self.config.sensor_angles()
        self.readings = read_sensors(self.car, self.track, angles, self.config.distance)  # SENSE
        if self.autopilot and not self.stopped:
            self.lost_frames = 0 if any(self.readings) else self.lost_frames + 1
            if self.lost_frames >= LOST_LIMIT:
                self.stopped = True
                self.car.speed = 0.0
        elif not self.autopilot:
            self.lost_frames = 0

        if self.stopped:
            self.steer = 0.0
            self.car.speed = 0.0
        else:
            self.steer = (brain(self.readings, self.last_steer, self.config.mode,
                                angles, self.config.kp) if self.autopilot else manual_steer)  # THINK
            self.last_steer = self.steer
            self.car.move(self.steer, self.config.turn_rate)  # ACT

        self.frames += 1
        self.wobble += abs(self.steer - self.prev_steer)
        self.prev_steer = self.steer
        if not on_line(self.track, self.car.x, self.car.y):
            self.frames_off_line += 1
        self._count_lap()

    def result(self, status):
        return {
            "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "source": "2d_simulation", "status": status,
            "controller": ("mixed" if len(self.modes_used) > 1 else
                           (self.config.mode if self.autopilot else "manual")),
            "kp": self.config.kp, "start_speed": self.config.speed,
            "end_speed": self.car.speed, "turn_rate": self.config.turn_rate,
            "sampled_speeds": ";".join(f"{v:g}" for v in sorted(self.speeds_used)),
            "angles": ";".join(map(str, self.config.sensor_angles())),
            "distance": self.config.distance, "laps": self.laps,
            "frames": self.frames, "off_line": self.frames_off_line,
            "wobble_raw": round(self.wobble / max(1, self.frames), 6),
            "sim_seconds": round(self.frames / FPS, 3),
            "wall_seconds": round(time.perf_counter() - self.started_at, 3),
            "lap_sim_seconds": ";".join(f"{v:.3f}" for v in self.lap_times),
            "stopped": self.stopped,
        }


def save_result(path, row):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    exists = path.exists() and path.stat().st_size > 0
    if exists:
        with path.open(newline="", encoding="utf-8") as stream:
            if next(csv.reader(stream), []) != list(row):
                raise ValueError(f"CSV columns differ: use a new output file: {path}")
    with path.open("a", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(row))
        if not exists:
            writer.writeheader()
        writer.writerow(row)


def run_headless(config, laps, max_frames, output):
    sim = Simulator(config)
    sim.set_autopilot(True)
    for _ in range(max_frames):
        sim.step()
        if sim.stopped or sim.laps >= laps:
            break
    status = "completed" if sim.laps >= laps else ("line_lost" if sim.stopped else "timeout")
    row = sim.result(status)
    save_result(output, row)
    print(f"{config.mode:4} speed={config.speed:g} KP={config.kp:g}: {status}; "
          f"laps={sim.laps}, off_line={sim.frames_off_line}, wobble={row['wobble_raw']}")
    return status == "completed"


def run_window(args, config):
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Self-driving 2D - AI-assisted teaching reference")
    clock = pygame.time.Clock()
    font = pygame.font.Font(None, 23)
    sim = Simulator(config)
    sim.set_autopilot(args.auto)
    paused = False
    finished_saved = False
    target_laps = args.laps
    message = "S = save measurements to CSV"
    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                key = event.key
                if key == pygame.K_ESCAPE:
                    running = False
                elif key == pygame.K_a:
                    sim.set_autopilot(not sim.autopilot)
                    finished_saved = False
                    target_laps = sim.laps + args.laps
                elif key == pygame.K_r:
                    sim.reset()
                    paused = False
                    finished_saved = False
                    target_laps = args.laps
                elif key == pygame.K_SPACE:
                    paused = not paused
                elif key in (pygame.K_1, pygame.K_2):
                    config.mode = "bang" if key == pygame.K_1 else "p"
                    config.angles = None
                    sim.reset()
                    finished_saved = False
                    target_laps = args.laps
                elif key == pygame.K_UP and not sim.stopped:
                    sim.car.speed += 0.5
                elif key == pygame.K_DOWN and not sim.stopped:
                    sim.car.speed = max(0.0, sim.car.speed - 0.5)
                elif key == pygame.K_s:
                    save_result(args.output, sim.result("snapshot"))
                    message = f"Saved: {args.output}"

        if not running:
            break
        if not paused:
            keys = pygame.key.get_pressed()
            manual = float(keys[pygame.K_RIGHT]) - float(keys[pygame.K_LEFT])
            old_laps = sim.laps
            sim.step(manual)
            if args.print_sensors and sim.frames % 15 == 0:
                print(sim.readings, flush=True)
            if sim.laps != old_laps:
                print(f"Lap {sim.laps}: {sim.lap_times[-1]:.3f} simulated seconds", flush=True)
            if sim.autopilot and not finished_saved and (sim.stopped or sim.laps >= target_laps):
                status = "completed" if sim.laps >= target_laps else "line_lost"
                save_result(args.output, sim.result(status))
                finished_saved = True
                paused = True
                message = f"{status.upper()} - saved: {args.output}; R = retry"

        screen.blit(sim.track, (0, 0))
        pygame.draw.line(screen, (70, 130, 80), (450, 100), (450, 130), 2)
        sim.car.draw(screen)
        points = sensor_points(sim.car, config.sensor_angles(), config.distance)
        # Նկարել ընթացիկ դիրքի ընթերցումը. այն չի օգտագործվում ղեկավարման մեջ։
        display_readings = read_sensors(sim.car, sim.track, config.sensor_angles(), config.distance)
        for (sx, sy), sees_line in zip(points, display_readings):
            pygame.draw.line(screen, (170, 180, 190), (sim.car.x, sim.car.y), (sx, sy), 1)
            pygame.draw.circle(screen, (0, 140, 70) if sees_line else (0, 100, 230),
                               (round(sx), round(sy)), 4)
        mode = "AUTO" if sim.autopilot else "MANUAL"
        lines = [f"{mode} | {config.mode} | speed {sim.car.speed:.1f} px/frame | KP {config.kp:g}",
                 f"off_line {sim.frames_off_line} | wobble(raw) {sim.wobble / max(1, sim.frames):.4f} | laps {sim.laps}",
                 f"sensors {''.join('1' if v else '0' for v in display_readings)} | lost {sim.lost_frames}/{LOST_LIMIT} | sim {sim.frames / FPS:.1f}s",
                 "Arrows: drive/speed | A: auto | 1: bang | 2: P | R: reset | Space: pause | S: CSV | Esc: quit",
                 message]
        if sim.stopped:
            lines.append("LINE LOST: STOPPED - press R to reset")
        elif paused:
            lines.append("PAUSED")
        for index, line in enumerate(lines):
            text = font.render(line, True, (160, 25, 25) if index == 5 else (25, 35, 45))
            screen.blit(text, (12, 8 + index * 21))
        pygame.display.flip()
        clock.tick(FPS)             # վերին սահման. չի երաշխավորում իրական 60 FPS
    pygame.quit()


def positive_float(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be finite and greater than zero")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("bang", "p"), default="p")
    parser.add_argument("--kp", type=positive_float, default=0.03)
    parser.add_argument("--speed", type=positive_float, default=2.0)
    parser.add_argument("--turn-rate", type=positive_float, default=TURN_RATE)
    parser.add_argument("--distance", type=positive_float, default=SENSOR_DISTANCE)
    parser.add_argument("--angles", help="comma-separated degrees; example: --angles=-30,30")
    parser.add_argument("--auto", action="store_true", help="autopilot; pause/save after target laps or stop")
    parser.add_argument("--headless", action="store_true", help="deterministic simulation without a window")
    parser.add_argument("--suite", action="store_true", help="run required bang/P simulation comparisons")
    parser.add_argument("--laps", type=int, default=3)
    parser.add_argument("--max-frames", type=int, default=18000)
    parser.add_argument("--output", default="results/trials.csv")
    parser.add_argument("--print-sensors", action="store_true")
    args = parser.parse_args()
    if args.laps <= 0 or args.max_frames <= 0:
        parser.error("laps and max-frames must be positive")
    angles = None
    if args.angles:
        try:
            angles = tuple(float(v) for v in args.angles.split(","))
        except ValueError:
            parser.error("angles must be comma-separated numbers")
        if (not angles or not all(math.isfinite(v) and -90 <= v <= 90 for v in angles)
                or tuple(sorted(set(angles))) != angles):
            parser.error("angles must be unique, increasing, between -90 and 90")
        if args.mode == "bang" and len(angles) != 2:
            parser.error("bang needs exactly two sensor angles")
    config = Config(args.mode, args.kp, args.speed, args.turn_rate, args.distance, angles)
    if args.suite:
        # Իրական կատարված փորձեր են միայն այս ծրագրի 2D մոդելի ներսում։
        trials = [Config(mode="bang", speed=s) for s in (2, 4, 6, 8, 10, 12)]
        trials.append(Config(mode="p", speed=4, kp=0.03))
        trials.extend(Config(mode="p", speed=s, kp=k)
                      for s in (5, 8) for k in (0.01, 0.03, 0.05, 0.08, 0.15))
        for trial in trials:
            run_headless(trial, args.laps, args.max_frames, args.output)
    elif args.headless:
        success = run_headless(config, args.laps, args.max_frames, args.output)
        raise SystemExit(0 if success else 2)
    else:
        run_window(args, config)


if __name__ == "__main__":
    main()
