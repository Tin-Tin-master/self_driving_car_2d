"""Measure 600 intervals between Pygame display updates in the local simulator."""
from functools import wraps
from pathlib import Path
from time import perf_counter_ns
import runpy
import sys

import pygame


def main():
    project = Path.cwd()
    entry = project / "main.py"
    if not entry.is_file():
        raise SystemExit("Նախ մտիր self-driving-2d պանակ։")

    target = 600
    samples = []
    previous = None
    original_flip = pygame.display.flip
    original_update = pygame.display.update

    def record():
        nonlocal previous
        if len(samples) == target:
            return
        now = perf_counter_ns()
        if previous is None:
            if pygame.key.get_pressed()[pygame.K_F8]:
                previous = now
            return

        samples.append((now - previous) / 1_000_000)
        previous = now
        if len(samples) == target:
            ordered = sorted(samples)
            p95 = ordered[(95 * target - 1) // 100]
            fps = 1000 * target / sum(samples)
            over = sum(ms > 50 for ms in samples)
            print(f"window: intervals={target}  avg_fps={fps:.2f}  "
                  f"p95={p95:.3f} ms  max={ordered[-1]:.3f} ms  over_50ms={over}",
                  flush=True)
            pygame.event.post(pygame.event.Event(pygame.QUIT))

    def instrument(present):
        @wraps(present)
        def measured(*args, **kwargs):
            result = present(*args, **kwargs)
            record()
            return result
        return measured

    sys.path.insert(0, str(project))
    pygame.display.flip = instrument(original_flip)
    pygame.display.update = instrument(original_update)
    try:
        runpy.run_path(str(entry), run_name="__main__")
    finally:
        pygame.display.flip = original_flip
        pygame.display.update = original_update
        sys.path.pop(0)
        if len(samples) < target:
            print(f"Անավարտ չափում՝ {len(samples)}/{target} միջակայք։", flush=True)


if __name__ == "__main__":
    main()
