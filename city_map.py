"""Seeded street layouts and shortest-distance routing for the city simulator."""
from dataclasses import dataclass, field
import heapq
import math
import random


def edge_key(a, b):
    return (a, b) if a < b else (b, a)


@dataclass(frozen=True)
class Lot:
    corners: tuple
    kind: str
    name: str
    name_en: str
    variant: int


@dataclass
class City:
    seed: int
    cols: int
    rows: int
    nodes: dict
    edges: frozenset
    lots: tuple
    start: int
    goal: int
    lights: frozenset = field(default_factory=frozenset)

    def __post_init__(self):
        neighbors = {node: [] for node in self.nodes}
        for a, b in self.edges:
            neighbors[a].append(b)
            neighbors[b].append(a)
        self.neighbors = {node: tuple(sorted(adj)) for node, adj in neighbors.items()}
        xs, ys = zip(*self.nodes.values())
        self.bounds = (min(xs), min(ys), max(xs), max(ys))

    def distance(self, a, b):
        return math.dist(self.nodes[a], self.nodes[b])

    def route(self, start, goal, blocked=()):
        """Shortest open route in world pixels, including both terminal nodes."""
        closed = {edge_key(a, b) for a, b in blocked}
        frontier = [(0.0, start)]
        costs = {start: 0.0}
        previous = {}
        while frontier:
            distance, node = heapq.heappop(frontier)
            if distance > costs[node]:
                continue
            if node == goal:
                path = [goal]
                while path[-1] != start:
                    path.append(previous[path[-1]])
                return path[::-1]
            for other in self.neighbors[node]:
                if edge_key(node, other) in closed:
                    continue
                candidate = distance + self.distance(node, other)
                if candidate < costs.get(other, math.inf):
                    costs[other] = candidate
                    previous[other] = node
                    heapq.heappush(frontier, (candidate, other))
        return []


def _street_axis(rng, count):
    positions = [0]
    for _ in range(1, count):
        positions.append(positions[-1] + rng.randint(107, 147))
    return positions


def _blocks(rng, cols, rows, streets):
    """Join disjoint pairs of blocks. Each resulting block keeps a street loop."""
    cells = [(x, y) for y in range(rows - 1) for x in range(cols - 1)]
    candidates = []
    for x, y in cells:
        corner = y * cols + x
        if x + 2 < cols:
            candidates.append(((x, y), (x + 1, y), (corner + 1, corner + cols + 1)))
        if y + 2 < rows:
            candidates.append(((x, y), (x, y + 1), (corner + cols, corner + cols + 1)))
    rng.shuffle(candidates)
    occupied = set()
    rectangles = []
    target = int(len(cells) * rng.uniform(.18, .37))
    for p, q, divider in candidates:
        if len(rectangles) >= target:
            break
        if p in occupied or q in occupied:
            continue
        occupied.update((p, q))
        streets.remove(divider)
        rectangles.append((p[0], p[1], q[0] + 1, q[1] + 1))
    rectangles.extend((x, y, x + 1, y + 1) for x, y in cells if (x, y) not in occupied)
    return sorted(rectangles)


def _district_lots(rng, cols, rows, nodes, rectangles):
    center = ((cols - 1) / 2, (rows - 1) / 2)

    def block_center(rect):
        x0, y0, x1, y1 = rect
        return (x0 + x1) / 2, (y0 + y1) / 2

    def distance_to_center(rect):
        x, y = block_center(rect)
        return abs(x - center[0]) + abs(y - center[1])

    square = min(rectangles, key=distance_to_center)
    pool = [r for r in rectangles if r != square]
    park, market, depot = rng.sample(pool, 3)
    landmarks = {
        square: ("plaza", "Հրապարակ", "Square"),
        park: ("park", "Պուրակ", "Gardens"),
        market: ("downtown", "Շուկա", "Market"),
        depot: ("industrial", "Դեպո", "Depot"),
    }
    lots = []
    for rect in rectangles:
        x0, y0, x1, y1 = rect
        midpoint = block_center(rect)
        if rect in landmarks:
            kind, name, name_en = landmarks[rect]
        else:
            name = name_en = ""
            if rng.random() < .16:
                kind = "park"
            elif math.dist(midpoint, center) < min(cols, rows) * .32:
                kind = "downtown"
            elif math.dist(midpoint, block_center(depot)) < 1.9:
                kind = "industrial"
            else:
                kind = "residential"
        grid_corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
        corners = tuple(nodes[y * cols + x] for x, y in grid_corners)
        lots.append(Lot(corners, kind, name, name_en, rng.randrange(1 << 30)))
    return tuple(lots)


def make_city(seed):
    rng = random.Random(seed)
    cols, rows = rng.randint(6, 9), rng.randint(5, 7)
    xs, ys = _street_axis(rng, cols), _street_axis(rng, rows)
    # A small shared shift per avenue makes the street plan coherent.
    row_shift = [rng.randint(-21, 21) for _ in ys]
    col_shift = [rng.randint(-17, 17) for _ in xs]
    nodes = {}
    streets = set()
    for row, y in enumerate(ys):
        for col, x in enumerate(xs):
            node = row * cols + col
            nodes[node] = (x + row_shift[row] + rng.randint(-5, 5),
                           y + col_shift[col] + rng.randint(-5, 5))
            if col:
                streets.add((node - 1, node))
            if row:
                streets.add((node - cols, node))

    rectangles = _blocks(rng, cols, rows, streets)
    lots = _district_lots(rng, cols, rows, nodes, rectangles)
    # Different rows and columns give each trip at least one turn.
    min_blocks = max(5, round((cols + rows - 2) * rng.uniform(.42, .68)))
    endpoints = []
    for a in nodes:
        for b in range(a + 1, len(nodes)):
            dx, dy = abs(a % cols - b % cols), abs(a // cols - b // cols)
            if min(dx, dy) >= 2 and dx + dy >= min_blocks:
                endpoints.append((a, b))
    start, goal = rng.choice(endpoints)
    if rng.randrange(2):
        start, goal = goal, start
    city = City(seed, cols, rows, nodes, frozenset(streets), lots, start, goal)
    junctions = [n for n, adj in city.neighbors.items() if len(adj) >= 3 and n not in (start, goal)]
    lights = set(rng.sample(junctions, max(1, round(len(junctions) * rng.uniform(.23, .45)))))
    path_junctions = [n for n in city.route(start, goal)[1:-1] if len(city.neighbors[n]) >= 3]
    if path_junctions and lights.isdisjoint(path_junctions):
        lights.add(rng.choice(path_junctions))
    city.lights = frozenset(lights)
    return city
