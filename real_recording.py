"""Export one continuous multi-car experiment on the offline, georeferenced map."""
import math

from city_drive_recording import _route_points, _vehicle_sample
from city_recording import _signals, _ticks, _xz
from city_sim import FIXED_DT
from real_drive import RealDrive
from real_map import make_real_city
from vehicle_dynamics import DEFAULT_SPEC
from vehicle_path import WORLD_PER_METRE


def _actors(sim):
    cars = [dict(_vehicle_sample(car), id=i, kind="car", moving=car.speed > .01)
            for i, car in enumerate(sim.cars[1:], 1)]
    people = [dict(id=person.id, kind=person.kind, x=round(person.x, 3), z=round(person.y, 3),
                   heading=round(person.heading, 6), speedMps=person.speed, moving=person.speed > 0)
              for person in sim.walkers if person.active]
    return cars + people


def record_real(seed, weather="clear", *, closure="detour"):
    city = make_real_city(seed)
    sim = RealDrive(city, weather, closure=closure)
    routes = {0: _route_points(sim.ego)}
    scene = {
        "seed": seed, "start": city.start, "goal": city.goal,
        "bounds": list(city.bounds), "initialLength": round(sim.initial_length, 3),
        "nodes": _xz(city.nodes[i] for i in range(len(city.nodes))),
        "edges": [list(edge) for edge in sorted(city.edges)],
        "lights": sorted(city.lights), "lots": [], "roofs": [], "bays": [],
        "driveRoutes": routes, "driveRoute": routes[0],
        "crossings": [{"kind": c.kind, "point": [c.x, c.y],
                       "axis": [math.cos(c.heading), math.sin(c.heading)]} for c in sim.crossings],
        "real": {**city.map_meta, "roads": city.map_roads, "buildings": city.map_buildings},
    }
    frames = []
    last_signature = None
    for tick in _ticks(sim):
        if sim.route_version not in routes:
            routes[sim.route_version] = _route_points(sim.ego)
        signals = _signals(sim, scene["lights"])
        signature = (signals, sim.state, len(sim.events), sim.route_version, sim.ego.segment)
        if tick % 2 == 0 or last_signature != signature or sim.finished:
            car = sim.ego
            a, b = car.route[car.segment:car.segment+2]
            frames.append(dict(
                _vehicle_sample(car), t=round(sim.time, 5), state=sim.state,
                routeVersion=sim.route_version, streetName=city.street_name(a, b),
                speed=round(car.speed * WORLD_PER_METRE, 4), remaining=round(sim.remaining, 4),
                travelled=round(sim.distance_travelled, 4), reroutes=sim.route_version,
                encounters=sum(c.yielded for c in sim.crossings), visited=list(sim.visited),
                path=list(sim.path), actors=_actors(sim), signals=signals,
                blocked=[{"a": a, "b": b, "time": t} for (a,b),t in sorted(sim.closures.items())],
            ))
        last_signature = signature
    return {
        "scenario": "real", "weather": weather, "closure": closure,
        "sightRangeM": sim.sight_range / WORLD_PER_METRE,
        "physics": {"worldUnitsPerMetre": WORLD_PER_METRE, "lengthM": DEFAULT_SPEC.length,
                    "widthM": DEFAULT_SPEC.width, "wheelbaseM": DEFAULT_SPEC.wheelbase,
                    "rearOverhangM": DEFAULT_SPEC.rear_overhang},
        "dt": 2 * FIXED_DT, "scene": scene, "frames": frames,
        "events": [list(e) for e in sim.events], "incidents": sim.incident_log,
    }
