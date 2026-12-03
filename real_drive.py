"""Run the city vehicle controller and sensed crossing incidents on a directed street map."""
from dataclasses import dataclass, field
import math
import random

from city_drive import CityDrive, Driver, NOSE, _background_routes
from city_map import edge_key
from city_visibility import RANGES, REACTION_TIME, visible
from vehicle_dynamics import preserve_smooth_standstill, stopping_distance
from vehicle_path import WORLD_PER_METRE


@dataclass
class Crossing:
    """A pedestrian or dog approaches the lane from the sidewalk."""
    id: int
    kind: str
    edge: tuple
    station: float
    x: float                       # Crossing line center, world units.
    y: float
    heading: float                 # Traffic bearing, not actor bearing.
    stations: dict = field(default_factory=dict)
    phase: str = "pending"
    seen: dict = field(default_factory=dict)
    committed: set = field(default_factory=set)
    activated_at: float = 0.
    cleared_at: float | None = None
    yielded: bool = False
    stopped: bool = False


@dataclass
class Walker:
    id: int
    kind: str
    x: float
    y: float
    heading: float
    speed: float = 0.              # Metres per second.
    active: bool = False
    lateral: float = 5.0           # Relative to the right traffic lane center.


def _make_driver(city, route, role, cruise, **kwargs):
    if len(route) < 2 or not city.legal_route(route) or not city.has_body_clearance(route):
        return None
    try:
        driver = Driver(city, route, role, cruise, **kwargs)
        if role != "ego" and any(g.enter < driver.station < g.release for g in driver.gates):
            # A parked initial vehicle cannot silently appear inside an
            # already controlled junction with no signal or reservation.
            return None
        return driver
    except ValueError:              # A short or acute turn can exceed the steering envelope.
        return None


def _extended_leader(city, route):
    end = route[-1]
    x, y = city.nodes[end]
    px, py = city.nodes[route[-2]]
    def alignment(n):
        tx, ty = city.nodes[n]
        return ((x-px)*(tx-x) + (y-py)*(ty-y)) / city.distance(end,n)
    future = sorted((n for n in city.neighbors[end] if n not in route),
                    key=alignment, reverse=True)
    # Some OSM links are only a few metres long. Extend beyond the actual
    # clearance envelope, even when this takes several map edges.
    attempts = [[*route,n] for n in future if city.allowed_turn(route[-2],end,n)]
    while attempts:
        path = attempts.pop(0)
        driver = _make_driver(city,path,"lead",8.3,start_station=17.,end_margin=8.)
        if driver is None:
            continue
        ego_end=driver.lane.node_stations[len(route)-1]
        if (driver.destination-ego_end>=18. and
                all(g.release+1. < driver.destination for g in driver.gates)):
            return driver
        if len(path)<len(route)+5:
            attempts.extend([*path,n] for n in city.neighbors[path[-1]]
                            if n not in path and city.allowed_turn(path[-2],path[-1],n))
    # On a terminal street the lead parks short of B, on a valid side street
    # that it takes at an earlier junction rather than occupying the ego berth.
    for i in range(len(route)-2, 0, -1):
        for n in city.neighbors[route[i]]:
            if n not in route:
                driver = _make_driver(city,[*route[:i+1],n],"lead",8.3,start_station=17.,end_margin=8.)
                if driver is not None and all(g.release+1. < driver.destination for g in driver.gates):
                    return driver
    raise ValueError("The route lacks a legal forward exit for its lead car")


def _cross_vehicle(city, base, excluded, allowed):
    for i, junction in enumerate(base[1:-1], 1):
        for incoming in city.nodes:
            if incoming in excluded or junction not in city.neighbors[incoming]:
                continue
            exits = sorted(city.neighbors[junction], key=lambda out: out in excluded)
            for out in exits:
                if out == incoming or edge_key(out,junction) not in allowed:
                    continue
                # Avoid parking on the follower's lane or its terminal approach.
                if out in excluded:
                    continue
                candidate = _make_driver(city,[incoming,junction,out],"traffic",8.5,end_margin=12.)
                if candidate is not None and all(g.release+1. < candidate.destination and
                        g.enter > 5. for g in candidate.gates):
                    return candidate
    return None


class RealDrive(CityDrive):
    """A deterministic experiment on measured streets; incident schedules and vehicles are simulated."""
    def __init__(self, city, weather="clear", *, closure="detour"):
        if weather not in RANGES or closure not in ("detour","no_route","none"):
            raise ValueError("Unknown real-drive weather or closure setting")
        self.weather, self.closure_mode = weather, closure
        self.sight_range = RANGES[weather]              # Legacy 90° forward sensor, in world units.
        self.incident_log = []
        self.closures = {}
        self.route_version = 0
        self._announced = False
        self._no_route = False
        self.walkers = []
        self.crossings = []
        super().__init__(city)
        self.planned_route = tuple(self.route)
        self.alternate = (self._alternate() if closure != "none" else self.route)
        if not self.alternate and closure == "detour":
            raise ValueError("The chosen route lacks a viable detour")
        future = self.alternate or self.route
        common = next((i for i,(a,b) in enumerate(zip(self.route,future)) if a!=b),len(self.route))
        fork = self.ego.lane.node_stations[max(1,common-1)]
        self._announce_at = min(40., max(3., .22*fork), .25*self.ego.lane.node_stations[1])
        # Controlled hazards lie on the route the trip will actually drive.
        future_lane = Driver(city, future, "preview", self.ego.cruise).lane
        self._place_crossings(future_lane, future)
        self._locate_crossings()

    def _make_fleet(self):
        city = self.city
        self.ego = _make_driver(city,self.route,"ego",11.8)
        if self.ego is None:
            raise ValueError("Initial route does not fit this vehicle")
        actual = list(city.detour_route) if self.closure_mode != "none" else list(self.route)
        self.cars = [self.ego, _extended_leader(city, actual)]
        excluded = set(self.route) | set(self.cars[1].route)
        # Keep independent commuter trips off the closed street. A directed
        # inbound side street and a legal exit create actual crossing traffic.
        permitted = city.edges - {edge_key(*city.demo_block)}
        self._cross = _cross_vehicle(city,actual,excluded,permitted)
        if self._cross is not None:
            self.cars.append(self._cross)
            excluded.update(self._cross.route)
        rng = random.Random(city.seed ^ 0xbfa436)
        for route in _background_routes(city,excluded,rng):
            # A mapped street can have a narrow passage or an adjacent solid
            # footprint. Keep the longest usable portion of a commuter route.
            cruise=rng.uniform(7.,10.)
            driver=None
            for count in range(len(route),1,-1):
                for start in range(len(route)-count+1):
                    local=route[start:start+count]
                    if city.route_length(local)<45.*WORLD_PER_METRE:
                        continue
                    driver=_make_driver(city,local,"traffic",cruise,end_margin=10.)
                    if driver is not None:
                        break
                if driver is not None:
                    break
            if driver is None:
                continue
            self.cars.append(driver)
            if len(self.cars)==3 or (len(self.cars)==4 and self._cross is not None):
                lead=_make_driver(city,driver.route,"traffic",7.6,start_station=14.,end_margin=3.)
                if lead is not None:
                    self.cars.append(lead)
            if len(self.cars)>=8:
                break
        # With a short sensing radius use a speed from which the car can still
        # stop while respecting both the existing jerk and braking limits.
        if self.weather == "fog":
            for driver in self.cars:
                driver.cruise = min(driver.cruise,3.7)

    def _alternate(self):
        main = self.route
        hinted = list(self.city.detour_route)
        i = 0
        while i+1 < min(len(main),len(hinted)) and main[i+1]==hinted[i+1]:
            i += 1
        i = min(i,len(main)-2)
        closed = {edge_key(*self.city.demo_block)}
        closed.update(edge_key(a,b) for a,b in zip(main[:i],main[1:i+1]))
        tail = self.city.route(main[i],self.city.goal,closed,previous=main[i-1] if i else None)
        return main[:i]+tail if tail else []

    def _log(self, event, **details):
        self.events.append((round(self.time,3),event))
        self.incident_log.append(dict(time=round(self.time,3),event=event,**details))

    def _place_crossings(self,lane,route):
        candidates = []
        for i,(a,b) in enumerate(zip(lane.node_stations,lane.node_stations[1:])):
            for frac in (.40,.55,.70,.26):
                s = a+(b-a)*frac
                if (s<=self._announce_at+25 or s>=lane.length-16
                    or min(s-a,b-s)<16 or lane.curvature_limit(s-8,s+8)>.008):
                    continue
                candidates.append((s,i))
        if not candidates:
            raise ValueError("Route lacks a straight approach for crossing experiments")
        first = min(candidates,key=lambda c:abs(c[0]-.26*lane.length))
        remaining = [c for c in candidates if c[0]>first[0]+32]
        if not remaining:
            first = min(candidates)
            remaining = [c for c in candidates if c[0]>first[0]+18]
        if not remaining:
            raise ValueError("Route lacks two separated crossings")
        second = min(remaining,key=lambda c: abs(c[0]-.67*lane.length))
        for ident,(kind,(station,i)) in enumerate(zip(("pedestrian","animal"),(first,second)),1000):
            pose = lane.pose(station)
            cross = Crossing(ident,kind,(route[i],route[i+1]),station,
                             pose.x*WORLD_PER_METRE,pose.y*WORLD_PER_METRE,pose.heading)
            self.crossings.append(cross)
            walker = Walker(ident,kind,0.,0.,pose.heading-math.pi*.5)
            self._walker_pose(cross,walker)
            self.walkers.append(walker)

    def _locate_crossings(self):
        # Compute the line along each driver's actual rear-axle curve, including
        # vehicles travelling in the opposite lane on a two-way street.
        for cross in self.crossings:
            cross.stations.clear()
            for driver in self.cars:
                for i,edge in enumerate(zip(driver.route,driver.route[1:])):
                    if edge_key(*edge)!=edge_key(*cross.edge):
                        continue
                    lo,hi = driver.lane.node_stations[i:i+2]
                    sign = 1. if edge == cross.edge else -1.
                    ux,uy = math.cos(cross.heading),math.sin(cross.heading)
                    for _ in range(28):
                        mid = (lo+hi)*.5
                        p = driver.lane.pose(mid)
                        proj = (p.x-cross.x/WORLD_PER_METRE)*ux+(p.y-cross.y/WORLD_PER_METRE)*uy
                        if proj*sign<0:
                            lo=mid
                        else:
                            hi=mid
                    cross.stations[driver]=(lo+hi)*.5
                    break

    def _report_closure(self):
        self._announced=True
        block = edge_key(*self.city.demo_block)
        closed = {block}
        if self.closure_mode == "no_route":
            # Close every physical access to B, so a full graph search can
            # prove the destination is disconnected.
            closed.update(e for e in self.city.edges if self.city.goal in e)
        self.closures.update((e,round(self.time,3)) for e in closed)
        self._log("collapse",edge=list(block),source="simulated_road_report")
        alt=self._alternate() if self.closure_mode=="detour" else self.city.route(
            self.ego.route[1], self.city.goal, self.closures)
        if not alt:
            self._no_route=True
            # Brake on the current approach. Pick a physically reachable stop
            # before entering the closure. The terminal state is set at rest.
            self.ego.destination = min(self.ego.destination,self.ego.station+
                                       stopping_distance(self.ego.speed,self.ego.acceleration)+3.)
            self._log("route_unavailable")
            return
        replacement=_make_driver(self.city,alt,"ego",self.ego.cruise,start_station=self.ego.station)
        if replacement is None:
            raise ValueError("Detour does not fit this vehicle")
        before=self.ego
        replacement.motion=before.motion
        replacement.sync()
        if math.hypot(replacement.x-before.x,replacement.y-before.y)>1e-5 or abs(
                math.remainder(replacement.heading-before.heading,2*math.pi))>1e-8:
            raise ValueError("Detour must preserve the occupied street and current pose")
        self._locks = {n:[(c,g) for c,g in held if c is not before] for n,held in self._locks.items()}
        self.ego=self.cars[0]=replacement
        self.route=list(alt)
        self.route_version+=1
        self._index_shared_lanes()
        self._sense_traffic()
        self._locate_crossings()
        self._log("rerouted", route=list(alt))

    @staticmethod
    def _walker_pose(cross,walker):
        right_x,right_y=-math.sin(cross.heading),math.cos(cross.heading)
        walker.x = cross.x + walker.lateral * right_x * WORLD_PER_METRE
        walker.y = cross.y + walker.lateral * right_y * WORLD_PER_METRE

    def _crossing_tick(self,dt):
        for cross,person in zip(self.crossings,self.walkers):
            if cross.phase=="cleared":
                continue
            if self.ego not in cross.stations or self._no_route:
                continue
            remaining=cross.stations[self.ego]-self.ego.station
            if cross.phase=="pending":
                if remaining>37 or remaining<0:
                    continue
                cross.phase="waiting"
                cross.activated_at=self.time
                person.active=True
                self._log(cross.kind+"_spawn",actor=person.id)
            # Perceive from the same pre-step snapshot as the vehicle controls.
            for driver,station in cross.stations.items():
                if driver in cross.seen or station<driver.station:
                    continue
                if visible((driver.x,driver.y),driver.heading,(person.x,person.y),self.sight_range):
                    cross.seen[driver]=self.time
                    available=station-driver.station-NOSE-1.8
                    response=driver.speed*REACTION_TIME + .5*max(0.,driver.acceleration)*REACTION_TIME**2
                    after_response=driver.speed+max(0.,driver.acceleration)*REACTION_TIME
                    if available < response+stopping_distance(after_response,driver.acceleration):
                        # The crossing user is still on the sidewalk. A car that
                        # has already committed passes before they enter the lane.
                        cross.committed.add(driver)
                    if driver is self.ego:
                        self._log(cross.kind+"_detected",actor=person.id,
                                  distanceM=round(math.hypot(person.x-driver.x,person.y-driver.y)
                                                   /WORLD_PER_METRE,3))
            if cross.phase=="waiting":
                # A pedestrian waits at the curb for a yielding vehicle. The
                # animal starts earlier, when the closest moving car has room
                # to brake. Neither is placed inside a moving car's footprint.
                if self.ego not in cross.seen:
                    continue
                clear=True
                for driver,station in cross.stations.items():
                    d=station-driver.station
                    if d < -4. or d > 40.:
                        continue
                    if driver in cross.committed or d < NOSE + 1.0:
                        clear=False
                    elif driver.speed>.15 and (cross.kind=="pedestrian" or
                            d-NOSE < stopping_distance(driver.speed,driver.acceleration)+1.25):
                        clear=False
                if not clear or self.time-cross.seen[self.ego]<REACTION_TIME:
                    continue
                cross.phase="moving"
                person.speed=1.55 if cross.kind=="pedestrian" else 2.15
            if cross.phase=="moving":
                person.lateral=max(-8.6,person.lateral-person.speed*dt)
                self._walker_pose(cross,person)
                if person.lateral<=-8.6:
                    cross.phase="cleared"
                    cross.cleared_at=self.time+dt
                    person.active=False
                    person.speed=0.
                    self._log(cross.kind+"_clear",actor=person.id)

    def _command(self,driver):
        proposed,reason=super()._command(driver)
        return preserve_smooth_standstill(driver.motion,proposed,self._dt),reason

    def _desired_speed(self,driver):
        target = driver.cruise
        # Keep a braking reserve before the next lower posted limit. Current
        # limits only reduce the driver's cruise preference, never boost speed.
        for i in range(driver.segment,len(driver.route)-1):
            ahead=max(0.,driver.lane.node_stations[i]-driver.station)
            if ahead>75.:
                break
            limit=self.city.speed_limit_mps(*driver.route[i:i+2])
            if limit is not None and limit<target:
                available=max(0.,ahead-2.3*driver.speed-2.)
                target=min(target,math.sqrt((.985*limit)**2+2.*available))
        return target

    def _incident_limit(self,driver,distance,reason):
        if self._no_route and driver is self.ego:
            reason="route_unavailable"
        for cross in self.crossings:
            if (cross.phase not in ("waiting","moving") or driver not in cross.seen
                    or driver in cross.committed):
                continue
            d=cross.stations[driver]-driver.station
            if d < NOSE + .3 or self.time-cross.seen[driver] < REACTION_TIME-1e-8:
                continue
            line=d-NOSE-1.8
            if line<distance:
                # Once the nose is too close to yield without a last-frame
                # impulse, proceed past the waiting sidewalk actor. Drivers
                # approaching from farther back still see the crossing.
                if driver.speed>.1 and line < 0. and cross.phase=="waiting":
                    continue
                distance,reason=max(0.,line),cross.kind
                if driver is self.ego and not cross.yielded:
                    cross.yielded=True
                    self._log(cross.kind+"_yield",actor=cross.id)
        return distance,reason

    def _tick(self,dt):
        if self.closure_mode!="none" and not self._announced and self.ego.station>=self._announce_at:
            self._report_closure()
        self._crossing_tick(dt)
        super()._tick(dt)
        for cross in self.crossings:
            if cross.phase in ("waiting","moving") and cross.yielded and not cross.stopped and self.ego.speed==0.:
                cross.stopped=True
                self._log(cross.kind+"_stopped",actor=cross.id)
        if self._no_route and self.finished:
            if self.events and self.events[-1][1]=="arrived":
                self.events.pop()
            self.state=self.ego.reason="no_route"
            self._log("no_route")

    @property
    def path(self):
        return self.route[self.ego.segment:] if self._no_route else super().path

    @property
    def visited(self):
        return self.route[:self.ego.segment+1] if self._no_route else super().visited
