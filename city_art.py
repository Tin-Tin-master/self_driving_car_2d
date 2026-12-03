"""Top-down city cartography. Only live traffic and the planned route redraw per frame."""

from dataclasses import dataclass
from math import atan2, ceil, cos, hypot, sin
import random


GROUND = "#213943"
SIDEWALK = "#687b78"
ASPHALT = "#273641"
ROUTE = "#5ce6d0"
GOAL = "#ffd283"


@dataclass(frozen=True)
class Projection:
    scale: float
    tx: float
    ty: float

    def __call__(self, point):
        x, y = point
        return round(x * self.scale + self.tx), round(y * self.scale + self.ty)


def _fit(city, width, height):
    x0, y0, x1, y1 = city.bounds
    margin = min(35, max(17, min(width, height) * .051))
    k = max(.01, min((width - 2 * margin) / (x1 - x0), (height - 2 * margin) / (y1 - y0)))
    return Projection(k, (width - k * (x0 + x1)) / 2, (height - k * (y0 + y1)) / 2)


def overview_point(city, rect, xy):
    """Screen coordinates under the same all-city projection as the visible map."""
    x, y = _fit(city, rect.width, rect.height)(xy)
    return rect.x + x, rect.y + y


def _mix(a, b, t):
    return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t


def _lot_point(lot, u, v):
    tl, tr, br, bl = lot.corners
    return _mix(_mix(tl, tr, u), _mix(bl, br, u), v)


def _lot_box(lot, left, top, right, bottom):
    return tuple(_lot_point(lot, u, v) for u, v in (
        (left, top), (right, top), (right, bottom), (left, bottom)))


def _offset(p, dx, dy):
    return p[0] + dx, p[1] + dy


def _local(center, angle, along, across):
    c, s = cos(angle), sin(angle)
    return center[0] + along * c - across * s, center[1] + along * s + across * c


ROOFS = {
    "residential": (("#838b8b", "#566d73"), ("#aa8979", "#795e5c"), ("#908077", "#68686a"),
                    ("#6d8791", "#4f6776"), ("#a79a85", "#7f7869")),
    "downtown": (("#758e9c", "#4d677f"), ("#828e9f", "#566681"), ("#85858e", "#6a6479")),
    "industrial": (("#8c9185", "#626e69"), ("#8595a0", "#5e7381"), ("#888e93", "#5b6977")),
}


def _buildings(lot):
    """Return stable world-space roof quads, types and roof accents for one block."""
    if lot.kind not in ROOFS:
        return ()
    rng = random.Random(lot.variant)
    nx = 2 if lot.kind == "residential" or rng.random() < .66 else 1
    ny = 2 if lot.kind != "industrial" else 1
    if lot.kind == "residential" and rng.random() < .42:
        nx = 3
    records = []
    for row in range(ny):
        for col in range(nx):
            l = .19 + .62 * col / nx + rng.uniform(0, .033)
            r = .19 + .62 * (col + 1) / nx - rng.uniform(.02, .055)
            t = .19 + .62 * row / ny + rng.uniform(0, .036)
            b = .19 + .62 * (row + 1) / ny - rng.uniform(.024, .05)
            quad = _lot_box(lot, l, t, r, b)
            records.append((quad, lot.kind, rng.randrange(20)))
    return tuple(records)


def _on_segment(point, a, b):
    """Closest point on the façade, including its ends."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / (dx * dx + dy * dy)
    return _mix(a, b, max(0, min(1, t)))


def _inside_lot(point, lot):
    for a, b in zip(lot.corners, lot.corners[1:] + lot.corners[:1]):
        if (b[0] - a[0]) * (point[1] - a[1]) < (b[1] - a[1]) * (point[0] - a[0]):
            return False
    return True


def _street_frontage(city):
    buildings = [record for lot in city.lots for record in _buildings(lot)]
    bounds = []
    for quad, _, _ in buildings:
        xs, ys = zip(*quad)
        bounds.append((min(xs), min(ys), max(xs), max(ys), quad))
    frontages = {}
    for edge in sorted(city.edges):
        a, b = (city.nodes[node] for node in edge)
        mid = _mix(a, b, .5)
        x, y = mid
        closest, anchor, distance = None, None, 32.0
        for left, top, right, bottom, quad in bounds:
            if left - distance <= x <= right + distance and top - distance <= y <= bottom + distance:
                for corner, other in zip(quad, quad[1:] + quad[:1]):
                    wall = _on_segment(mid, corner, other)
                    gap = hypot(x - wall[0], y - wall[1])
                    if gap < distance:
                        closest, anchor, distance = quad, wall, gap
        if closest is None:
            # A park or a large setback can leave a block without a street-facing
            # building. Put a small kiosk just behind the sidewalk, in bounds.
            angle = atan2(b[1] - a[1], b[0] - a[0])
            toward_center = _mix((city.bounds[0], city.bounds[1]), (city.bounds[2], city.bounds[3]), .5)
            candidates = []
            for side in (1, -1):
                pos = _local(mid, angle, 0, side * 27.5)
                lot = next((lot for lot in city.lots if _inside_lot(pos, lot)), None)
                rank = 2 if lot is None else int(lot.kind in ("park", "plaza"))
                candidates.append((rank, hypot(pos[0] - toward_center[0], pos[1] - toward_center[1]), side))
            _, _, side = min(candidates)
            closest = tuple(_local(mid, angle, u, side * v)
                            for u, v in ((-7, 24.5), (7, 24.5), (7, 30.5), (-7, 30.5)))
            anchor = _mix(closest[0], closest[1], .5)
            buildings.append((closest, "kiosk", (edge[0] * 17 + edge[1]) % 5))
        frontages[edge] = (closest, anchor)
    return buildings, frontages


class CityArt:
    def __init__(self, pg):
        self.pg = pg
        self.city = None
        self.layers = {}
        self.work = {}
        self.fonts = {}

    def _prepare(self, city, actors=()):
        if self.city is not city:
            self.city = city
            self.layers.clear()
            self.work.clear()
            self.buildings, self.frontages = _street_frontage(city)
            self.bays = {}
        # The shuttle follows its curb lane and turns in the widened ends.
        # Its waypoints are fixed at generation, even after the vehicle parks.
        bays = {}
        for actor in actors:
            if actor.kind == "car" and actor.loop:
                a, b = (city.nodes[n] for n in actor.street)
                first = actor.waypoints[0]
                cross = (b[0]-a[0])*(first[1]-a[1]) - (b[1]-a[1])*(first[0]-a[0])
                bays[actor.street] = 1 if cross > 0 else -1
        if self.bays != bays:
            self.bays = bays
            self.layers.clear()

    def _font(self, size):
        if size not in self.fonts:
            candidate = self.pg.font.match_font("dejavusans", bold=True)
            self.fonts[size] = self.pg.font.Font(candidate, size)
        return self.fonts[size]

    def _poly(self, screen, p, color, points):
        self.pg.draw.polygon(screen, color, [p(q) for q in points])

    def _line(self, screen, p, color, a, b, width=1):
        self.pg.draw.line(screen, color, p(a), p(b), max(1, round(width * p.scale)))

    def _dot(self, screen, p, color, xy, radius):
        self.pg.draw.circle(screen, color, p(xy), max(1, round(radius * p.scale)))

    def _tree(self, screen, p, xy, r):
        self._dot(screen, p, "#283e3c", _offset(xy, 2.5, 3), r + .8)
        self._dot(screen, p, "#376356", xy, r)
        self._dot(screen, p, "#57816a", _offset(xy, -.8, -1), r * .76)
        if r * p.scale >= 4:
            self._dot(screen, p, "#71967a", _offset(xy, -1.35, -1.8), r * .34)

    def _lot(self, screen, p, lot):
        def xy(u, v):
            return _lot_point(lot, u, v)
        surface = {"park": "#355d50", "plaza": "#68796f", "residential": "#44564f",
                   "industrial": "#4c5a60", "downtown": "#465762"}[lot.kind]
        self._poly(screen, p, surface, _lot_box(lot, .08, .08, .92, .92))
        rng = random.Random(lot.variant)
        if lot.kind == "park":
            self._poly(screen, p, "#416954", _lot_box(lot, .15, .15, .85, .85))
            for strip in (.20,.39,.58,.77):
                self._poly(screen,p,"#446d58",_lot_box(lot,strip,.16,strip+.06,.84))
            self._line(screen, p, "#839379", xy(.14, .77), xy(.84, .30), 3)
            self._line(screen, p, "#738970", xy(.39, .60), xy(.51, .13), 2.4)
            if lot.variant % 3 == 0:
                bank = [(0.48,.62),(.56,.53),(.66,.53),(.75,.61),(.72,.70),(.64,.75),(.53,.73)]
                self._poly(screen, p, "#58877b", [xy(u, v) for u, v in bank])
                self._line(screen, p, "#84ac95", xy(.56,.64), xy(.65,.61), 1.5)
            for u in (.33,.63):
                v=.83-.67*u
                self._line(screen,p,"#2d4d42",xy(u,v),xy(u+.06,v-.032),3)
                self._line(screen,p,"#aeab83",xy(u,v-.015),xy(u+.06,v-.047),1.6)
            for _ in range(15):
                u, v = rng.uniform(.17,.83), rng.uniform(.17,.83)
                if abs(v - (.9 - .7 * u)) > .075:
                    self._tree(screen, p, xy(u, v), rng.uniform(3.0,5.2))
        elif lot.kind == "plaza":
            self._poly(screen, p, "#8c9685", _lot_box(lot,.20,.19,.80,.81))
            for t in (.29,.42,.55,.68):
                self._line(screen, p, "#768374", xy(t,.19), xy(t,.81), 1)
            for t in (.32,.51,.68):
                self._line(screen, p, "#748578", xy(.20,t), xy(.80,t), 1)
            self._dot(screen,p,"#596e68",xy(.51,.51),11)
            self._dot(screen,p,"#a7ae96",xy(.50,.50),10)
            self._dot(screen,p,"#53948c",xy(.50,.50),7)
            self._dot(screen,p,"#c3d0ac",xy(.50,.49),2.5)
            for u, v in ((.24,.23),(.74,.76),(.24,.76),(.74,.23)):
                self._tree(screen, p, xy(u,v),4.5)
        else:
            for _ in range(3 if lot.kind == "residential" else 2):
                u = rng.uniform(.20,.80)
                self._tree(screen,p,xy(u, .14 if rng.random() < .5 else .86),rng.uniform(2.7,4.4))

    def _roof(self, screen, p, record):
        quad, kind, variant = record
        a,b,c,d = quad
        def xy(u,v):
            return _mix(_mix(a,b,u),_mix(d,c,u),v)
        if kind == "kiosk":
            self._poly(screen, p, "#2a393b", [_offset(q, 2, 3) for q in quad])
            self._poly(screen, p, ("#9d988c", "#939f97", "#9299a4")[variant % 3], quad)
            self._poly(screen, p, "#ba886d", [a, b, xy(1, .35), xy(0, .35)])
            for u in (.16, .45, .74):
                self._line(screen, p, "#dbc29b", xy(u, .02), xy(u, .32), 1.4)
            return
        roof, rim = ROOFS[kind][variant % len(ROOFS[kind])]
        rise = 4 if kind == "downtown" else 2.5
        self._poly(screen,p,"#26363e",[_offset(q,4,5.5) for q in quad])
        self._poly(screen,p,rim,[_offset(q,0,rise) for q in quad])
        self._poly(screen,p,roof,quad)
        self._line(screen,p,"#acb1a2",a,b,1)
        if kind == "residential":
            self._line(screen,p,rim,xy(.5,.05),xy(.5,.95),1.5)
            self._line(screen,p,rim,xy(.07,.06),xy(.5,.24))
            self._line(screen,p,rim,xy(.5,.76),xy(.94,.95))
        else:
            offsets = (.22,.41,.60,.79) if kind == "industrial" else (.2,.75)
            for u in offsets:
                self._line(screen,p,rim,xy(u,.14),xy(u,.82),2)
            self._poly(screen,p,"#4f6e7c",[xy(.39,.27),xy(.59,.27),xy(.59,.56),xy(.39,.56)])
            self._line(screen,p,"#9bb1b4",xy(.39,.27),xy(.59,.27),1.5)
            if kind == "industrial":
                for u in (.18,.24):
                    self._dot(screen,p,"#586e72",xy(u,.66),3.4)
                    self._dot(screen,p,"#a1aaa1",xy(u,.64),2.6)
                    self._dot(screen,p,"#75848a",xy(u,.63),1.1)
            elif variant % 2:
                for v in (.34,.43):
                    self._line(screen,p,"#849eb1",xy(.40,v),xy(.58,v),1)
        if kind == "residential" and variant % 3 != 0:
            chimney=xy(.74,.28)
            self._dot(screen,p,rim,_offset(chimney,.8,1.1),2.2)
            self._dot(screen,p,"#c0ab94",chimney,1.6)
        if variant % 5 != 0:
            for u in (.24,.62):
                self._line(screen,p,"#e4c991",_offset(xy(u,1),0,1),_offset(xy(u+.10,1),0,1),1.7)

    def _streets(self, screen, p):
        city = self.city
        streets = [(a,b,city.nodes[a],city.nodes[b]) for a,b in sorted(city.edges)]
        for color, width in (("#374d55",46), (SIDEWALK,44), ("#929b89",36), (ASPHALT,34)):
            for node_a, node_b, a, b in streets:
                self._line(screen,p,color,a,b,width)
                side = self.bays.get((node_a, node_b))
                if side:
                    angle = atan2(b[1] - a[1], b[0] - a[0])
                    # At each end of its trip the car turns back toward the
                    # curb. The outer margin follows the complete car body.
                    contour = ((12, -4), (13, 0), (18, 5), (21, 7), (26, 7), (30, 5),
                               (35, 2), (40, 0), (41, -4))
                    for start, sign in ((a, 1), (b, -1)):
                        self._poly(screen, p, color, [_local(start, angle, sign * u, side * (width / 2 + v))
                                                     for u, v in contour])
            for pos in city.nodes.values():
                self._dot(screen,p,color,pos,width/2)
        for start,end,a,b in streets:
            length = hypot(b[0]-a[0],b[1]-a[1])
            direction = atan2(b[1]-a[1],b[0]-a[0])
            for dist in range(27, int(length-24), 16):
                self._line(screen,p,"#76817b",_local(a,direction,dist,0),
                           _local(a,direction,min(dist+5,length-24),0),1)
            for node, pos, flip in ((start,a,0),(end,b,3.141593)):
                if node not in city.lights:
                    continue
                for strip in (-13.5,-9,-4.5,0,4.5,9,13.5):
                    self._line(screen,p,"#b0b4a1",_local(pos,direction+flip,16,strip),
                               _local(pos,direction+flip,20,strip),2.0)

    def _static(self, size, p, landmarks=False):
        screen = self.pg.Surface(size)
        screen.fill(GROUND)
        w,h=size
        pitch=max(15,round(33*p.scale))
        for x in range(round(p.tx)%pitch,w,pitch):
            self.pg.draw.line(screen,"#27414a",(x,0),(x,h))
        for y in range(round(p.ty)%pitch,h,pitch):
            self.pg.draw.line(screen,"#27414a",(0,y),(w,y))
        for lot in self.city.lots:
            self._lot(screen,p,lot)
        for record in self.buildings:
            self._roof(screen,p,record)
        self._streets(screen,p)
        if landmarks:
            self._landmarks(screen,p)
        return screen

    def _landmarks(self, surface, p):
        # Place each name on the block it describes, leaving the streets visible.
        font=self._font(12 if p.scale >= 1 else 11)
        armenian=all(font.metrics("ՔՇՊ"))
        for lot in self.city.lots:
            name=lot.name if armenian else lot.name_en
            if not name:
                continue
            text=font.render(name,True,"#e2e3c8")
            width,height=text.get_size()
            if width+12 > hypot(lot.corners[0][0]-lot.corners[1][0],
                                lot.corners[0][1]-lot.corners[1][1]) * p.scale * .75:
                continue
            x,y=p(_lot_point(lot,.5,.72))
            box=(x-width//2-4,y-height//2,width+8,height+1)
            self.pg.draw.rect(surface,"#334942",box,border_radius=3)
            surface.blit(text,(x-width//2,y-height//2))

    def _signal(self, surface, p, sim, node):
        xy=sim.city.nodes[node]
        r=max(2, round(2.5*p.scale))
        colors={"green":"#68e6a9","amber":"#ffd179","red":"#ff806c"}
        for horizontal, dx,dy in ((True,20,-20),(False,-20,20)):
            at=p(_offset(xy,dx,dy))
            state=sim.light_state(node,horizontal=horizontal)
            if p.scale < 1.45:
                self.pg.draw.circle(surface,"#162b32",at,r+1)
                self.pg.draw.circle(surface,colors[state],at,r)
            else:
                x,y=at
                self.pg.draw.rect(surface,"#14292e",(x-3, y-6, 7, 14),border_radius=2)
                for i, phase in enumerate(("red","amber","green")):
                    color=colors[phase] if state == phase else "#455952"
                    self.pg.draw.circle(surface,color,(x,y-4+i*4),2)

    def _route_and_history(self, surface, p, sim):
        car=(sim.x,sim.y)
        for a,b in zip(sim.visited,sim.visited[1:]):
            self._line(surface,p,"#438c89",sim.city.nodes[a],sim.city.nodes[b],2.4)
        if sim.visited:
            self._line(surface,p,"#438c89",sim.city.nodes[sim.visited[-1]],car,2.4)
        route=[car]+[sim.city.nodes[node] for node in sim.path[1:]]
        for a,b in zip(route,route[1:]):
            self._line(surface,p,"#236c71",a,b,6)
            self._line(surface,p,ROUTE,a,b,2.7)
            if hypot(b[0]-a[0],b[1]-a[1])*p.scale>=53:
                t=atan2(b[1]-a[1],b[0]-a[0])
                mid=_mix(a,b,.56)
                chevron=[_local(mid,t,-3,-3),_local(mid,t,2,0),_local(mid,t,-3,3)]
                self.pg.draw.lines(surface,"#b2f3d9",False,[p(v) for v in chevron],max(1,round(p.scale)))

    def _closure(self, surface, p, sim, edge):
        a,b=(sim.city.nodes[n] for n in edge)
        mid=_mix(a,b,.5)
        quad, wall = self.frontages[edge]
        self._poly(surface,p,"#686459",quad)
        a0,b0,c0,d0=quad
        center=_mix(a0,c0,.5)
        self._poly(surface,p,"#484c49",[_mix(a0,b0,.27),_mix(b0,c0,.36),center,_mix(c0,d0,.26)])
        for tip in (a0, wall, c0):
            elbow=_mix(center,tip,.44)
            self._line(surface,p,"#302f32",center,_offset(elbow,1,-2),2)
            self._line(surface,p,"#302f32",_offset(elbow,1,-2),tip,1.5)
        age = max(0, sim.time - sim.closure_times[edge])
        front = _mix(wall, mid, min(1, age / .65))
        self._line(surface, p, "#74695d", wall, front, 4)
        for i in range(5):
            pos = _mix(wall, front, (i + .4) / 5)
            self._dot(surface, p, "#a29377", _offset(pos, i % 3 - 1, 1 - i % 2), 1.8)
        heading=atan2(b[1]-a[1], b[0]-a[0])
        growth = min(1, age / .8)
        if growth > .12:
            outline = ((-9,-16),(5,-17),(10,8),(4,17),(-8,15))
            self._poly(surface, p, "#463c3d", [_local(front, heading, u * growth, v * growth)
                                              for u, v in outline])
        for index, (u, v, radius) in enumerate(((-2,-13,4),(4,-5,6),(-4,3,7),(3,12,5))):
            flight = max(0, min(1, (age - index * .035) / .65))
            q = _mix(wall, _local(mid, heading, u, v), flight)
            r = radius * (.35 + .65 * flight)
            self._poly(surface, p, "#a48970", [_offset(q,-r,0),_offset(q,-r/2,-r),_offset(q,r/2,-r/2),
                                               _offset(q,r,r/2),_offset(q,-r/4,r)])
        for direction in (-1,1):
            q=_local(mid,heading,direction*12,0)
            self._line(surface,p,"#f3ab72",_local(q,heading,0,-16),_local(q,heading,0,16),2.5)
            for v in (-12,-6,1,7,13):
                self._line(surface,p,"#683f39",_local(q,heading,0,v),_local(q,heading,0,v+1),1.8)
        if age < 1.8:
            for i in range(7):
                phi=i*2.399
                q=_offset(front,cos(phi)*(2+age*5),sin(phi)*(2+age*4))
                self._dot(surface,p,"#b8a991",q,max(.8,4-age*1.7))

    def _car(self, s, p, pos, heading, color, ego=False):
        x,y=p(pos)
        # Keep vehicles recognizable at full-city scale.
        unit=max(.76 if ego else .60,p.scale)
        c,sine=cos(heading),sin(heading)
        def corners(points):
            return [(round(x+unit*(u*c-v*sine)),round(y+unit*(u*sine+v*c))) for u,v in points]
        rim=[(-7,-3),(-5,-4),(4,-4),(7,-2.7),(7,2.7),(4,4),(-5,4),(-7,3)]
        self.pg.draw.polygon(s,"#0d2730",corners([(u+1.4,v+1.6) for u,v in rim]))
        if ego:
            self.pg.draw.circle(s,"#8df7dc",(x,y),max(8,round(10*unit)),1)
        self.pg.draw.polygon(s,color,corners(rim))
        self.pg.draw.polygon(s,"#345469",corners([(-3,-2.8),(3,-2.6),(3,2.6),(-3,2.8)]))
        self.pg.draw.line(s,"#d9edd9",*corners([(5.8,-2),(5.8,2)]),max(1,round(unit)))
        self.pg.draw.line(s,"#f19b86",*corners([(-6,-2.3),(-6,-.6)]),1)

    def _actors(self, surface, p, sim):
        for i,actor in enumerate(sim.actors):
            if not actor.active: continue
            xy=(actor.x,actor.y)
            h=actor.heading
            if (actor.kind in ("pedestrian","animal") and sim.state == actor.kind
                    and hypot(actor.x-sim.x,actor.y-sim.y) < 65):
                self.pg.draw.circle(surface,"#f2ba7e",p(xy),max(5,round(7*p.scale)),1)
            if actor.kind=="car":
                self._car(surface,p,xy,h,("#d4a48a","#87a6c0","#c7b1c5","#dfc78e")[i%4])
            elif actor.kind=="pedestrian":
                self._dot(surface,p,"#13282f",_offset(xy,1,1),3.4)
                self._line(surface,p,"#f4bba3",_local(xy,h,0,-2.2),_local(xy,h,0,2.2),2.9)
                self._dot(surface,p,"#ffdba7",xy,1.8)
            elif actor.kind=="animal":
                for side in (-1,1):
                    self._line(surface,p,"#c58b63",_local(xy,h,-2,0),
                               _local(xy,h,-3.6,side*2.3),1.4)
                self._line(surface,p,"#dca47a",_local(xy,h,-2.6,0),_local(xy,h,2.9,0),3.1)
                self._dot(surface,p,"#f2c38c",_local(xy,h,3.2,.1),2)
                self._line(surface,p,"#bb8056",_local(xy,h,-3,0),_local(xy,h,-5,-2.3),1.5)

    def _pin(self,surface,p,point,key):
        x,y=p(point)
        if not (0 <= x < surface.get_width() and 0 <= y < surface.get_height()): return
        dx=8 if key=="A" else -8
        # Anchor the tag clear of the street so arrival/start does not hide the ego.
        lx,ly=x+dx,y-13
        if x < 15: lx=x+10
        if x > surface.get_width()-15: lx=x-10
        if ly<10: ly=y+15
        color=ROUTE if key=="A" else GOAL
        self.pg.draw.line(surface,color,(x,y),(lx,ly),2)
        self.pg.draw.circle(surface,"#183138",(lx,ly),10)
        self.pg.draw.circle(surface,color,(lx,ly),8)
        label=self._font(12).render(key,True,"#172c31")
        surface.blit(label,(lx-label.get_width()//2,ly-label.get_height()//2))

    def _live(self, surface, p, sim):
        self._route_and_history(surface,p,sim)
        for node in sim.city.lights:
            self._signal(surface,p,sim,node)
        for edge in sim.blocked:
            self._closure(surface,p,sim,edge)
        self._actors(surface,p,sim)
        self._pin(surface,p,sim.city.nodes[sim.city.start],"A")
        self._pin(surface,p,sim.city.nodes[sim.city.goal],"B")
        self._car(surface,p,(sim.x,sim.y),sim.heading,"#6cebd0",True)

    def _target(self, key, rect):
        target=self.work.get(key)
        if target is None or target.get_size()!=rect.size:
            target=self.pg.Surface(rect.size)
            self.work[key]=target
        return target

    def draw_overview(self, surface, rect, sim):
        self._prepare(sim.city,sim.actors)
        p = _fit(sim.city,rect.width,rect.height)
        old=self.layers.get("overview")
        if old is None or old.get_size()!=rect.size:
            old=self._static(rect.size,p,landmarks=True)
            self.layers["overview"]=old
        screen=self._target("overview",rect)
        screen.blit(old,(0,0))
        self._live(screen,p,sim)
        surface.blit(screen,rect.topleft)

    def draw_close(self, surface, rect, sim):
        self._prepare(sim.city,sim.actors)
        k=max(1.05,min(2.5,min(rect.width/162,rect.height/93)))
        x0,y0,x1,y1=sim.city.bounds
        margin=20
        base_p=Projection(k,-(x0-margin)*k,-(y0-margin)*k)
        base_size=(ceil((x1-x0+2*margin)*k)+1,ceil((y1-y0+2*margin)*k)+1)
        old=self.layers.get("close")
        if old is None or old[0]!=k:
            old=(k,self._static(base_size,base_p))
            self.layers["close"]=old
        screen=self._target("close",rect)
        cx,cy=base_p((sim.x,sim.y))
        left=max(0,min(cx-rect.width//2,base_size[0]-rect.width))
        top=max(0,min(cy-rect.height//2,base_size[1]-rect.height))
        screen.fill(GROUND)
        screen.blit(old[1],(0,0),(left,top,rect.width,rect.height))
        p=Projection(k,base_p.tx-left,base_p.ty-top)
        self._live(screen,p,sim)
        surface.blit(screen,rect.topleft)
