"""Drive a repeatable urban trip from A to B with the graphical or batch runner."""
import argparse
import secrets

from city_map import make_city
from city_recording import CLOSURES, PLAYER_SCENARIOS, WEATHER, check_closure, check_weather, measured_run
from city_visibility import VisibilitySim
from city_sim import CitySim, FIXED_DT, SCENARIOS


RATES = (1, 2, 4)


def new_trip(seed, scenario):
    return CitySim(make_city(seed), scenario)


def run_headless(sim):
    # Include enough time for detours, queues and multiple signal cycles.
    time_limit = max(600, sim.initial_length / 5)
    for _ in range(int(time_limit / FIXED_DT)):
        if sim.finished:
            break
        sim.step(FIXED_DT)
    print(f"seed={sim.city.seed} scenario={sim.scenario} status={sim.state} "
          f"start={sim.city.start} goal={sim.city.goal} "
          f"planned={sim.initial_length:.0f}px travelled={sim.distance_travelled:.0f}px "
          f"encounters={sim.encounters} reroutes={sim.reroutes} elapsed={sim.time:.1f}s")
    return 0 if sim.finished else 1


def run_window(sim, rate=1):
    import pygame
    from city_view import CityView, HEIGHT, WIDTH

    pygame.init()
    try:
        desktop_w, desktop_h = pygame.display.get_desktop_sizes()[0]
        scale = min(1, desktop_w * 0.96 / WIDTH, desktop_h * 0.92 / HEIGHT)
        size = (max(1, int(WIDTH * scale)), max(1, int(HEIGHT * scale)))
        screen = pygame.display.set_mode(size, pygame.RESIZABLE)
        pygame.display.set_caption("Self-driving 2D | City A–B")
        view = CityView(pygame, screen)
        clock = pygame.time.Clock()
        increase_keys = (pygame.K_EQUALS, pygame.K_PLUS, pygame.K_KP_PLUS)
        decrease_keys = (pygame.K_MINUS, pygame.K_KP_MINUS)
        paused = False
        accumulator = 0.0
        while True:
            elapsed = min(clock.tick(60) / 1000.0, 0.25)
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return 0
                if event.type == pygame.VIDEORESIZE:
                    view.screen = pygame.display.get_surface()
                if event.type != pygame.KEYDOWN:
                    continue
                key = event.key
                if key == pygame.K_ESCAPE:
                    return 0
                if key == pygame.K_SPACE:
                    paused = not paused
                    elapsed = accumulator = 0.0
                elif key in (pygame.K_r, pygame.K_n, pygame.K_TAB):
                    seed, scenario = sim.city.seed, sim.scenario
                    if key == pygame.K_n:
                        seed = (seed + 1 + secrets.randbelow(999_999)) % 1_000_000
                    elif key == pygame.K_TAB:
                        scenario = SCENARIOS[(SCENARIOS.index(scenario) + 1) % len(SCENARIOS)]
                    sim = new_trip(seed, scenario)
                    paused = False
                    elapsed = accumulator = 0.0
                elif key in increase_keys:
                    rate = RATES[min(len(RATES) - 1, RATES.index(rate) + 1)]
                elif key in decrease_keys:
                    rate = RATES[max(0, RATES.index(rate) - 1)]
            if not paused and not sim.finished:
                accumulator += elapsed * rate
                while accumulator >= FIXED_DT and not sim.finished:
                    sim.step(FIXED_DT)
                    accumulator -= FIXED_DT
            view.draw(sim, paused=paused, rate=rate)
            pygame.display.flip()
    finally:
        pygame.quit()


def main(argv=None):
    parser = argparse.ArgumentParser(description="Drive from A to B in a seeded 2D city.")
    parser.add_argument("--seed", type=int, help="City number. Reuse it to replay the same trip.")
    parser.add_argument("--scenario", choices=PLAYER_SCENARIOS)
    parser.add_argument("--weather", choices=WEATHER, default="clear",
                        help="Conditions for the real city or pedestrian visibility experiment")
    parser.add_argument("--closure", choices=CLOSURES, default="detour")
    parser.add_argument("--headless", action="store_true", help="Print the result without opening a window.")
    parser.add_argument("--rate", type=int, choices=RATES, default=1, help="Window playback speed.")
    parser.add_argument("--3d", dest="view_3d", action="store_true", help="Open the 3D city player in your browser.")
    args = parser.parse_args(argv)
    if args.scenario is None:
        args.scenario = "real" if args.view_3d else "mixed"
    seed = args.seed if args.seed is not None else secrets.randbelow(1_000_000)
    try:
        check_weather(args.scenario, args.weather)
        check_closure(args.scenario, args.closure)
    except ValueError as error:
        parser.error(str(error))
    if (args.view_3d or args.scenario in ("visibility", "dynamics", "real")) and not args.headless:
        from city_3d import serve, parse_seed
        try:
            parse_seed(seed)
        except ValueError as error:
            parser.error(str(error))
        return serve(seed, args.scenario, rate=args.rate, weather=args.weather, closure=args.closure)
    if args.scenario == "real":
        from verify_city import print_trip
        return print_trip(seed, args.scenario, args.weather, args.closure)
    if args.scenario == "dynamics":
        from city_drive import CityDrive
        sim = CityDrive(make_city(seed))
        time_limit = max(600, sim.initial_length / 5)
        for _ in range(int(time_limit / FIXED_DT)):
            if sim.finished:
                break
            sim.step(FIXED_DT)
        print(f"seed={seed} scenario=dynamics status={sim.state} cars={len(sim.cars)} "
              f"distance={sim.ego.station:.1f}m elapsed={sim.time:.2f}s")
        return 0 if sim.finished else 1
    if args.scenario == "visibility":
        sim = VisibilitySim(make_city(seed), args.weather)
        status = run_headless(sim)
        print("weather=" + args.weather, measured_run(sim))
        return status
    sim = new_trip(seed, args.scenario)
    if args.headless:
        return run_headless(sim)
    return run_window(sim, args.rate)


if __name__ == "__main__":
    raise SystemExit(main())
