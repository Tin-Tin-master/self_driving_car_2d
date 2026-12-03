"""An offline OpenStreetMap neighbourhood with a directed passenger-car road graph."""

from collections import defaultdict
from copy import copy
from functools import lru_cache
import heapq
from importlib.resources import files
import json
import math
import re

from city_map import edge_key
from building_clearance import BuildingClearance
from vehicle_path import LanePath, WORLD_PER_METRE


ROAD_TYPES = {
    "motorway",
    "trunk",
    "primary",
    "secondary",
    "tertiary",
    "unclassified",
    "residential",
    "living_street",
    "road",
    "motorway_link",
    "trunk_link",
    "primary_link",
    "secondary_link",
    "tertiary_link",
    "service",
}


class Projection:
    """First-order local east/south metric coordinates on the WGS84 ellipsoid."""

    def __init__(self, latitude, longitude):
        self.lat, self.lon = latitude, longitude
        phi = math.radians(latitude)
        e2 = 0.0066943799901413165
        root = math.sqrt(1 - e2 * math.sin(phi) ** 2)
        self.east = math.radians(1) * 6378137 / root * math.cos(phi)
        self.north = math.radians(1) * 6378137 * (1 - e2) / root**3

    def project(self, lat, lon):
        return (
            (lon - self.lon) * self.east * WORLD_PER_METRE,
            (self.lat - lat) * self.north * WORLD_PER_METRE,
        )

    def unproject(self, x, z):
        return (
            self.lat - z / (self.north * WORLD_PER_METRE),
            self.lon + x / (self.east * WORLD_PER_METRE),
        )


def _direction(tags):
    access = next(
        (
            tags[k]
            for k in ("motorcar", "motor_vehicle", "vehicle", "access")
            if k in tags
        ),
        "",
    )
    if (
        tags.get("highway") not in ROAD_TYPES
        or access in ("no", "private", "delivery", "agricultural")
        or tags.get("area") == "yes"
        or tags.get("service") in ("parking_aisle", "driveway")
        or tags.get("oneway") in ("reversible", "alternating")
    ):
        return ()
    oneway = tags.get("oneway:motor_vehicle", tags.get("oneway", ""))
    if oneway == "-1":
        return (-1,)
    if oneway in ("yes", "1", "true") or (
        not oneway
        and (
            tags.get("junction") in ("roundabout", "circular")
            or tags["highway"] == "motorway"
        )
    ):
        return (1,)
    return (1, -1)


def _speed(tags, direction):
    # OSM's unqualified numeric maxspeed is km/h; unresolved textual or
    # conditional limits have no measured maximum for this simulation.
    raw = tags.get("maxspeed:" + direction, tags.get("maxspeed", ""))
    match = re.fullmatch(
        r"\s*([0-9]+(?:[.][0-9]+)?)\s*(km/h|kph|mph)?\s*", str(raw), re.I
    )
    if not match:
        return None
    speed = float(match[1]) * (
        0.44704 if (match[2] or "").lower() == "mph" else 1 / 3.6
    )
    return speed if speed > 0 else None


def _simplify(nodes, xy, tolerance):
    """Indices retained by Douglas–Peucker; every original point stays in the display mesh."""
    retain = {0, len(nodes) - 1}
    stack = [(0, len(nodes) - 1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        ax, ay = xy[nodes[a]]
        bx, by = xy[nodes[b]]
        dx, dy = bx - ax, by - ay
        norm = dx * dx + dy * dy
        best, largest = None, 0.0
        for i in range(a + 1, b):
            px, py = xy[nodes[i]]
            t = (
                max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / norm))
                if norm
                else 0.0
            )
            residual = math.hypot(px - ax - t * dx, py - ay - t * dy)
            if residual > largest:
                best, largest = i, residual
        if largest > tolerance:
            retain.add(best)
            stack.extend(((a, best), (best, b)))
    return sorted(retain)


class RealCity:
    """A locally metric geographic map; neighbours list outgoing motor-vehicle edges only."""

    def route(self, start, goal, blocked=(), previous=None):
        closed = {edge_key(a, b) for a, b in blocked}
        start_state = (previous, start)
        parents, costs = {}, {start_state: 0.0}
        work = [(0.0, 0, start_state)]
        serial = 0
        while work:
            length, _, state = heapq.heappop(work)
            prev, node = state
            if length != costs[state]:
                continue
            if node == goal:
                path = [node]
                while state in parents:
                    state = parents[state]
                    path.append(state[1])
                return path[::-1]
            for nxt in self.neighbors[node]:
                if edge_key(node, nxt) in closed or not self.allowed_turn(
                    prev, node, nxt
                ):
                    continue
                new_state = (node, nxt)
                cost = length + self.distance(node, nxt)
                if cost < costs.get(new_state, math.inf):
                    costs[new_state] = cost
                    parents[new_state] = state
                    serial += 1
                    heapq.heappush(work, (cost, serial, new_state))
        return []

    def allowed_turn(self, before, via, after):
        if after not in self.neighbors.get(via, ()):
            return False
        if before is None:
            return True
        return before != after and (before, via, after) not in self.forbidden

    def legal_route(self, route):
        return bool(route) and all(
            self.allowed_turn(route[i - 1] if i else None, a, b)
            for i, (a, b) in enumerate(zip(route, route[1:]))
        )

    def distance(self, a, b):
        return self.lengths[edge_key(a, b)]

    def street_name(self, a, b):
        return self.edge_info[edge_key(a, b)]["name"]

    def has_body_clearance(self, route):
        """Whether a driveable modelled vehicle body can clear the street's solid buildings."""
        return self._clearance.clear_route(tuple(route))

    def speed_limit_mps(self, a, b):
        """Lowest posted numeric limit on this directed segment, in m/s."""
        return self.speed_limits.get((a, b))

    def route_length(self, route):
        return sum(self.distance(a, b) for a, b in zip(route, route[1:]))


def read_map(document):
    elements = document["elements"]
    geo = {e["id"]: (e["lat"], e["lon"]) for e in elements if e["type"] == "node"}
    ways = [e for e in elements if e["type"] == "way"]
    streets = [w for w in ways if _direction(w.get("tags", {}))]
    source_points = {n for w in streets for n in w["nodes"] if n in geo}
    if not source_points:
        raise ValueError("Map has no motor-vehicle roads")
    latitudes, longitudes = zip(*(geo[n] for n in source_points))
    city = RealCity()
    city.projection = Projection(
        (min(latitudes) + max(latitudes)) * 0.5,
        (min(longitudes) + max(longitudes)) * 0.5,
    )
    xy = {n: city.projection.project(*p) for n, p in geo.items()}
    adjacent = defaultdict(set)
    ways_for = {}
    permitted = set()
    raw_limits = {}
    for way in sorted(streets, key=lambda w: w["id"]):
        directions = _direction(way["tags"])
        for a, b in zip(way["nodes"], way["nodes"][1:]):
            if a == b or a not in geo or b not in geo or xy[a] == xy[b]:
                continue
            adjacent[a].add(b)
            adjacent[b].add(a)
            ways_for.setdefault(edge_key(a, b), way)
            for u, v, orientation in ((a, b, "forward"), (b, a, "backward")):
                limit = _speed(way["tags"], orientation)
                if limit is not None:
                    raw_limits[u, v] = min(raw_limits.get((u, v), math.inf), limit)
            if 1 in directions:
                permitted.add((a, b))
            if -1 in directions:
                permitted.add((b, a))
    restricted_nodes = {
        m["ref"]
        for e in elements
        if e["type"] == "relation" and e.get("tags", {}).get("type") == "restriction"
        for m in e["members"]
        if m["role"] == "via" and m["type"] == "node"
    }

    def label(a, b):
        tags = ways_for[edge_key(a, b)]["tags"]
        return tags.get("name:hy") or tags.get("name") or tags.get("name:en") or ""

    endpoints = set(restricted_nodes) & adjacent.keys()
    for n, others in adjacent.items():
        if len(others) != 2:
            endpoints.add(n)
            continue
        a, b = others
        if (
            label(n, a) != label(n, b)
            or ((a, n) in permitted) != ((n, b) in permitted)
            or ((b, n) in permitted) != ((n, a) in permitted)
        ):
            endpoints.add(n)
    # Trace through non-branching polyline shape nodes and keep original coordinates for rendering.
    chains = []
    todo = set(ways_for)
    for start in sorted(adjacent, key=lambda n: (n not in endpoints, n)):
        for other in sorted(adjacent[start]):
            if edge_key(start, other) not in todo:
                continue
            chain = [start, other]
            todo.remove(edge_key(start, other))
            while chain[-1] not in endpoints:
                tail = chain[-1]
                following = sorted(
                    m for m in adjacent[tail] if edge_key(tail, m) in todo
                )
                if not following:
                    break
                m = following[0]
                todo.remove(edge_key(tail, m))
                chain.append(m)
            keep = _simplify(chain, xy, 2.0 * WORLD_PER_METRE)
            if chain[0] == chain[-1] and len(keep) < 4:
                keep = sorted(set(keep + [len(chain) // 3, 2 * len(chain) // 3]))
            for a, b in zip(keep, keep[1:]):
                if chain[a] != chain[b]:
                    chains.append(chain[a : b + 1])
    ids = sorted({c[0] for c in chains} | {c[-1] for c in chains})
    node_id = {n: i for i, n in enumerate(ids)}
    city.osm_nodes = tuple(ids)
    city.geo_points = {i: geo[n] for i, n in enumerate(ids)}
    city.nodes = {i: xy[n] for i, n in enumerate(ids)}
    city.neighbors = {i: set() for i in city.nodes}
    city.edge_info, city.lengths, city.speed_limits = {}, {}, {}
    city.map_roads = []
    incident_way = {}
    for chain in chains:
        a, b = node_id[chain[0]], node_id[chain[-1]]
        k = edge_key(a, b)
        length = sum(math.dist(xy[u], xy[v]) for u, v in zip(chain, chain[1:]))
        directions = []
        if (chain[0], chain[1]) in permitted:
            directions.append((a, b))
        if (chain[1], chain[0]) in permitted:
            directions.append((b, a))
        wayids = list(
            dict.fromkeys(
                ways_for[edge_key(u, v)]["id"] for u, v in zip(chain, chain[1:])
            )
        )
        name = label(*chain[:2])
        record = dict(
            a=a,
            b=b,
            name=name,
            wayId=wayids[0],
            wayIds=wayids,
            points=[tuple(round(q, 3) for q in xy[n]) for n in chain],
            directions=directions,
            oneway=len(directions) == 1,
        )
        for u, v in directions:
            along = chain if u == a else list(reversed(chain))
            posted = [
                raw_limits[pair] for pair in zip(along, along[1:]) if pair in raw_limits
            ]
            if posted:
                city.speed_limits[u, v] = min(posted)
        record["limitsKmh"] = [
            None
            if (u, v) not in city.speed_limits
            else round(city.speed_limits[u, v] * 3.6, 3)
            for u, v in directions
        ]
        city.map_roads.append(record)
        # Source way touching each end can differ after a degree-two chain was merged.
        incident_way[a, b] = wayids[0]
        incident_way[b, a] = wayids[-1]
        if k not in city.lengths or length < city.lengths[k]:
            city.edge_info[k] = record
            city.lengths[k] = length
        for u, v in directions:
            city.neighbors[u].add(v)
    city.neighbors = {n: tuple(sorted(v)) for n, v in city.neighbors.items()}
    city.edges = frozenset(city.lengths)
    city.forbidden = set()
    for e in elements:
        tags = e.get("tags", {})
        if e["type"] != "relation" or tags.get("type") != "restriction":
            continue
        members = {m["role"]: m for m in e["members"]}
        if not all(r in members for r in ("from", "via", "to")):
            continue
        via = members["via"]
        if via["type"] != "node" or via["ref"] not in node_id:
            continue
        if {"motor_vehicle", "motorcar"} & set(tags.get("except", "").split(";")):
            continue
        rule = tags.get("restriction:motorcar", tags.get("restriction", ""))
        k = node_id[via["ref"]]
        previous = [
            a
            for a in city.nodes
            if k in city.neighbors[a] and members["from"]["ref"] == incident_way[k, a]
        ]
        target = members["to"]["ref"]
        for a in previous:
            for b in city.neighbors[k]:
                same = target == incident_way[k, b]
                if rule == "no_u_turn" and target == members["from"]["ref"]:
                    same = same and b == a
                if (rule.startswith("only_") and not same) or (
                    rule.startswith("no_") and same
                ):
                    city.forbidden.add((a, k, b))
    raw_signals = [
        xy[e["id"]]
        for e in elements
        if e["type"] == "node" and e.get("tags", {}).get("highway") == "traffic_signals"
    ]
    junctions = [
        node_id[n] for n in endpoints if n in node_id and len(adjacent[n]) >= 3
    ]
    lights = set()
    for p in raw_signals:
        if not junctions:
            break
        near = min(junctions, key=lambda n: math.dist(city.nodes[n], p))
        if math.dist(city.nodes[near], p) <= 35 * WORLD_PER_METRE:
            lights.add(near)
    city.lights = frozenset(lights)
    city.junctions = frozenset(junctions)
    city.map_buildings = []
    xs, ys = zip(*city.nodes.values())
    city.bounds = min(xs), min(ys), max(xs), max(ys)
    city.lots = ()
    city.cols = city.rows = 0
    city.map_meta = dict(
        title="Երևան",
        attribution="© OpenStreetMap contributors",
        sourceUrl="https://www.openstreetmap.org/#map=16/{:.5f}/{:.5f}".format(
            city.projection.lat, city.projection.lon
        ),
        licenseUrl="https://www.openstreetmap.org/copyright",
        boundsWgs84=[min(longitudes), min(latitudes), max(longitudes), max(latitudes)],
        nodeCount=len(city.nodes),
        streetCount=len({r["name"] for r in city.map_roads if r["name"]}),
        worldUnitsPerMetre=WORLD_PER_METRE,
    )
    return city


@lru_cache(maxsize=1)
def _base():
    data = json.loads(
        files("citydata").joinpath("yerevan.json").read_text(encoding="utf-8")
    )
    city = read_map(data)
    building_data = json.loads(
        files("citydata").joinpath("buildings.json").read_text(encoding="utf-8")
    )
    for building in building_data["buildings"]:
        item = {
            "id": building["id"],
            "points": [
                [round(v, 3) for v in city.projection.project(lat, lon)]
                for lon, lat in building["ring"]
            ],
        }
        tags = building.get("tags", {})
        item["kind"] = tags.get("building", "yes")
        try:
            height = float(tags.get("height", "").strip().removesuffix("m").strip())
            if 1 <= height <= 300:
                item["heightM"] = height
        except ValueError:
            try:
                levels = float(tags.get("building:levels", ""))
                if 1 <= levels <= 90:
                    item["levels"] = levels
            except ValueError:
                pass
        if tags.get("name"):
            item["name"] = tags["name"]
        city.map_buildings.append(item)
    city._clearance = BuildingClearance(city.nodes, city.map_buildings)
    city.map_meta.update(
        title="Երևան · Կենտրոն",
        sourceDataUrl=data["source"],
        extractedOn=data["fetchedOn"],
        buildingCount=len(city.map_buildings),
    )
    return city


def _fits(city, route):
    if len(route) < 2 or not city.legal_route(route) or len(set(route)) != len(route):
        return False
    lengths = [
        math.dist(city.nodes[a], city.nodes[b]) / WORLD_PER_METRE
        for a, b in zip(route, route[1:])
    ]
    if min(lengths) < 25.0 or max(lengths) > 420.0:
        return False
    try:
        LanePath([city.nodes[n] for n in route])
    except ValueError:
        return False
    return True


def _mission(city, start, goal):
    route = city.route(start, goal)
    if len(route) < 5 or len(route) > 15 or not _fits(city, route):
        return None
    if not 450.0 < city.route_length(route) / WORLD_PER_METRE < 1600.0:
        return None
    # Avoid a destination at a cul-de-sac and provide room for both crossing events.
    if (
        sum(
            city.distance(a, b) / WORLD_PER_METRE > 55 for a, b in zip(route, route[1:])
        )
        < 3
    ):
        return None
    if not any(n not in route for n in city.neighbors[goal]):
        return None
    for i in range(2, len(route) - 1):
        a, b = route[i : i + 2]
        closed = {edge_key(a, b)}
        prefix = route[: i + 1]
        blocked = closed | {edge_key(u, v) for u, v in zip(prefix, prefix[1:])}
        extra = city.route(a, goal, blocked, previous=route[i - 1])
        detour = prefix[:-1] + extra if extra else []
        if (
            len(detour) > 18
            or not _fits(city, detour)
            or city.route_length(detour) > city.route_length(route) * 2.4
        ):
            continue
        if not any(
            n not in detour and city.allowed_turn(detour[-2], goal, n)
            for n in city.neighbors[goal]
        ):
            continue
        if not any(
            n not in route and city.allowed_turn(route[-2], goal, n)
            for n in city.neighbors[goal]
        ):
            continue
        return (start, goal, (a, b), tuple(route), tuple(detour))
    return None


@lru_cache(maxsize=1)
def _missions():
    city = _base()
    # Hand-picked start and destination OSM IDs resolve against the bundled, versioned
    # extract. The actual path, detour and their legality are always computed from the graph.
    pairs = json.loads(
        files("citydata").joinpath("missions.json").read_text(encoding="utf-8")
    )
    index = {n: i for i, n in enumerate(city.osm_nodes)}
    selected = []
    for a, b in pairs:
        item = _mission(city, index[a], index[b])
        if not item:
            raise ValueError(f"Invalid stored test journey {a} → {b}")
        selected.append(item)
    return tuple(selected)


def make_real_city(seed):
    city = copy(_base())
    missions = _missions()
    start, goal, block, _, detour = missions[(seed - 17) % len(missions)]
    city.seed = seed
    city.start, city.goal = start, goal
    city.demo_block = block
    city.detour_route = list(detour)
    return city
