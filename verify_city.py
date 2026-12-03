"""Repeat the city regressions without opening a window or writing any files."""
import unittest
from importlib.util import find_spec
import os
from pathlib import Path
import subprocess
import sys


def run_tests():
    modules = ["test_city", "test_city_3d", "test_city_visibility", "test_vehicle_path",
               "test_vehicle_dynamics", "test_city_drive", "test_real_map", "test_real_drive",
               "test_real_recording"]
    modules += [name for name in ("test_route_sim", "test_road_atlas") if find_spec(name)]
    if find_spec("test_line_entry"):
        if find_spec("pygame"):
            modules.append("test_line_entry")
        else:
            print("Գծին հետևելու թեստերի համար գործարկիր --verify-ը Pygame պարունակող միջավայրից։", flush=True)
    suite = unittest.defaultTestLoader.loadTestsFromNames(modules)
    passed = unittest.TextTestRunner(verbosity=1).run(suite).wasSuccessful()
    # In the standalone bundle the two older lessons each have their own
    # main.py. Run each in its original import context in a fresh interpreter.
    if find_spec("archived_lessons"):
        if not find_spec("pygame"):
            print("Ձվաձև ուղու և ուսումնական տվիչների լրացուցիչ ստուգումների համար անհրաժեշտ է Pygame։")
        else:
            base = Path(__file__).parent / "archived_lessons"
            launch = ("import sys, unittest; sys.path.insert(0, sys.argv[1]); "
                      "unittest.main(module=None, argv=['unittest', '-q', sys.argv[2]])")
            env = {**os.environ, "SDL_VIDEODRIVER":"dummy", "SDL_AUDIODRIVER":"dummy",
                   "PYGAME_HIDE_SUPPORT_PROMPT":"1"}
            for folder, test in (("oval", "test_line_entry"), ("reference","test_core")):
                if folder == "oval" and find_spec("test_line_entry"):
                    continue
                print(f"{folder} / {test}", flush=True)
                result = subprocess.run([sys.executable, "-B", "-c", launch, str(base/folder), test], env=env)
                passed = passed and result.returncode == 0
    return 0 if passed else 1


def print_trip(seed, scenario, weather, closure="detour"):
    from city_recording import record_trip
    trip = record_trip(seed, scenario, weather, closure=closure)
    last = trip["frames"][-1]
    print(f"seed={seed} scenario={scenario} weather={weather} status={last['state']} elapsed={last['t']:.2f}s")
    if scenario == "real":
        print(f"cars={1+len([a for a in trip['frames'][0]['actors'] if a['kind']=='car'])} "
              f"distance={last['travelled']/trip['physics']['worldUnitsPerMetre']:.1f}m reroutes={last['reroutes']}")
        for entry in trip["incidents"]:
            print(f"{entry['time']:7.2f}s  {entry['event']}")
    return 0 if last["state"] in ("arrived", "no_route") else 1
