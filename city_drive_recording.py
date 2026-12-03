"""Record a metric traffic simulation for the city player.

Positions and legacy distances use map units for the renderer. Quantities
marked M, Mps, Mps2 and Rad belong to the vehicle model's SI coordinate frame.
"""
import math

from city_drive import CityDrive
from city_map import make_city
from city_recording import _scene, _signals, _ticks
from city_sim import FIXED_DT
from vehicle_dynamics import DEFAULT_SPEC
from vehicle_path import WORLD_PER_METRE


def _vehicle_sample(car):
    return {
        "x": round(car.x, 4), "z": round(car.y, 4), "heading": round(car.heading, 7),
        "speedMps": round(car.speed, 5), "accelMps2": round(car.acceleration, 5),
        "steerRad": round(car.steer, 6), "yawRateRadS": round(car.yaw_rate, 6),
        "lateralAccelMps2": round(car.lateral_acceleration, 5),
        "stationM": round(car.station, 5),
        "gapM": None if car.leader_gap is None else round(car.leader_gap, 4),
        "leadId": car.leader_id,
        "role": car.role, "state": car.reason,
    }


def _route_points(ego):
    lane = ego.lane
    intervals = max(1, math.ceil(lane.length / 1.5))
    geometry = []
    center_offset = DEFAULT_SPEC.length / 2 - DEFAULT_SPEC.rear_overhang
    for i in range(intervals + 1):
        s = lane.length * i / intervals
        p = lane.pose(s)
        x = (p.x + center_offset * math.cos(p.heading)) * WORLD_PER_METRE
        z = (p.y + center_offset * math.sin(p.heading)) * WORLD_PER_METRE
        geometry.append([round(s, 5), round(x, 4), round(z, 4)])
    return geometry


def record_dynamics(seed):
    sim = CityDrive(make_city(seed))
    scene, _ = _scene(sim)
    scene["driveRoute"] = _route_points(sim.ego)
    frames = []
    last_changes = None
    for tick in _ticks(sim):
        signals = _signals(sim, scene["lights"])
        changes = (signals, sim.state, len(sim.events), len(sim.visited))
        if tick % 2 == 0 or changes != last_changes or sim.finished:
            cars = [
                dict(_vehicle_sample(car), id=i, kind="car", moving=car.speed > .01)
                for i, car in enumerate(sim.cars[1:], 1)
            ]
            frames.append(dict(
                _vehicle_sample(sim.ego), t=round(sim.time, 5), state=sim.state,
                speed=round(sim.ego.speed * WORLD_PER_METRE, 4),
                remaining=round(sim.remaining, 4), travelled=round(sim.distance_travelled, 4),
                reroutes=0, encounters=0, visited=list(sim.visited), path=list(sim.path),
                actors=cars, blocked=[], signals=signals,
            ))
        last_changes = changes
    return {
        "scene": scene, "scenario": "dynamics", "dt": 2 * FIXED_DT,
        "physics": {"worldUnitsPerMetre": WORLD_PER_METRE, "lengthM": DEFAULT_SPEC.length,
                    "widthM": DEFAULT_SPEC.width, "wheelbaseM": DEFAULT_SPEC.wheelbase,
                    "rearOverhangM": DEFAULT_SPEC.rear_overhang},
        "frames": frames, "events": [list(event) for event in sim.events],
    }
