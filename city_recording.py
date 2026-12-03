"""Export an urban trip for the browser using the same model as the 2D window."""
from city_art import _street_frontage
from city_map import make_city
from city_sim import CitySim, FIXED_DT, SCENARIOS
from city_visibility import VisibilitySim


PLAYER_SCENARIOS = ("real", "dynamics", *SCENARIOS, "visibility")
WEATHER = ("clear", "fog")
CLOSURES = ("detour", "no_route", "none")
SAMPLE_TICKS = 2
SIGNAL_CODE = {"green": "g", "amber": "a", "red": "r"}


def _xz(points):
    return [[round(x, 3), round(z, 3)] for x, z in points]


def _curb_bays(sim):
    bays = []
    for actor in sim.actors:
        if actor.kind == "car" and actor.loop:
            a, b = actor.street
            ax, az = sim.city.nodes[a]
            bx, bz = sim.city.nodes[b]
            x, z = actor.waypoints[0]
            cross = (bx - ax) * (z - az) - (bz - az) * (x - ax)
            bays.append([a, b, 1 if cross > 0 else -1])
    return sorted(bays)


def _scene(sim):
    city = sim.city
    buildings, frontages = _street_frontage(city)
    roofs = []
    roof_ids = {}
    for i, (corners, kind, variant) in enumerate(buildings):
        roofs.append({"id": i, "corners": _xz(corners), "kind": kind, "variant": variant})
        roof_ids[corners] = i
    # Closure records use the same façade and point of impact as the 2D view.
    damage = {
        edge: {"a": edge[0], "b": edge[1], "roof": roof_ids[quad],
               "wall": [round(wall[0], 3), round(wall[1], 3)]}
        for edge, (quad, wall) in frontages.items()
    }
    scene = {
        "seed": city.seed, "start": city.start, "goal": city.goal,
        "bounds": list(city.bounds), "initialLength": round(sim.initial_length, 3),
        "nodes": _xz(city.nodes[node] for node in range(len(city.nodes))),
        "edges": [list(edge) for edge in sorted(city.edges)],
        "lights": sorted(city.lights),
        "lots": [{"corners": _xz(lot.corners), "kind": lot.kind, "name": lot.name,
                  "nameEn": lot.name_en, "variant": lot.variant} for lot in city.lots],
        "roofs": roofs, "bays": _curb_bays(sim),
    }
    return scene, damage


def _signals(sim, lights):
    return "".join(SIGNAL_CODE[sim.light_state(node, horizontal)]
                   for node in lights for horizontal in (True, False))


def _frame(sim, damage, signals, previous_positions):
    actors = []
    for i, actor in enumerate(sim.actors):
        if actor.active:
            actors.append({
                "id": i, "kind": actor.kind, "x": round(actor.x, 3), "z": round(actor.y, 3),
                "heading": round(actor.heading, 5),
                "moving": i < len(previous_positions) and previous_positions[i] != (actor.x, actor.y),
            })
    return {
        "t": round(sim.time, 3), "x": round(sim.x, 3), "z": round(sim.y, 3),
        "heading": round(sim.heading, 5), "speed": round(sim.speed, 3), "state": sim.state,
        "remaining": round(sim.remaining, 3), "travelled": round(sim.distance_travelled, 3),
        "reroutes": sim.reroutes, "encounters": sim.encounters,
        "visited": list(sim.visited), "path": list(sim.path), "actors": actors,
        "blocked": [dict(damage[edge], time=round(sim.closure_times[edge], 3))
                    for edge in sorted(sim.blocked)],
        "signals": signals,
    }


def check_weather(scenario, weather):
    if scenario not in PLAYER_SCENARIOS:
        raise ValueError("Unknown city scenario.")
    if weather not in WEATHER:
        raise ValueError("Unknown weather.")
    if weather == "fog" and scenario not in ("visibility", "real"):
        raise ValueError("Fog is available on the real map and in the visibility experiment.")


def measured_run(sim):
    """Use the same public measurement precision as the recording frames."""
    metrics = sim.visibility_metrics()
    return {key: round(value, 3) if isinstance(value, float) else value
            for key, value in metrics.items()}


def _ticks(sim):
    max_ticks = int(max(600, sim.initial_length / 5) / FIXED_DT)
    for tick in range(max_ticks + 1):
        yield tick
        if sim.finished:
            return
        sim.step(FIXED_DT)
    raise RuntimeError("The city simulation did not reach a terminal state within its time limit.")


def _capture(sim, scene, damage):
    frames = []
    signature = None
    previous_positions = []
    for tick in _ticks(sim):
        signals = _signals(sim, scene["lights"])
        # Segments distinguish a moving actor turning at a waypoint from one
        # continuing down the same street. Only continuous poses are interpolated.
        current = (sim.state, len(sim.events), len(sim.visited), signals,
                   tuple((actor.segment, actor.active, actor.parked) for actor in sim.actors))
        if tick % SAMPLE_TICKS == 0 or current != signature or sim.finished:
            frames.append(_frame(sim, damage, signals, previous_positions))
        signature = current
        previous_positions = [(actor.x, actor.y) for actor in sim.actors]
    return frames


def check_closure(scenario, closure):
    if closure not in CLOSURES or (scenario != "real" and closure != "detour"):
        raise ValueError("Closure options apply to the real map.")


def record_trip(seed, scenario="mixed", weather="clear", *, closure="detour"):
    """Record the selected trip and, for the experiment, measure the paired condition."""
    check_weather(scenario, weather)
    check_closure(scenario, closure)
    if scenario == "real":
        from real_recording import record_real
        return record_real(seed, weather, closure=closure)
    if scenario == "dynamics":
        from city_drive_recording import record_dynamics
        return record_dynamics(seed)
    city = make_city(seed)
    experiment = scenario == "visibility"
    sim = VisibilitySim(city, weather) if experiment else CitySim(city, scenario)
    scene, damage = _scene(sim)
    frames = _capture(sim, scene, damage)
    trip = {"scene": scene, "scenario": scenario, "dt": SAMPLE_TICKS * FIXED_DT,
            "frames": frames, "events": [list(event) for event in sim.events]}
    if experiment:
        scene["crossing"] = {"edge": list(sim.crossing_edge), "point": list(sim.crossing_point),
                             "axis": list(sim.crossing_axis)}
        other_weather = "fog" if weather == "clear" else "clear"
        peer = VisibilitySim(city, other_weather)
        for _ in _ticks(peer):
            pass
        trip["experiment"] = {
            "weather": weather,
            "runs": {weather: measured_run(sim), other_weather: measured_run(peer)},
        }
    return trip
