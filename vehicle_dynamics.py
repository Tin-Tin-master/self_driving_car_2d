"""Forward-only, flat-road passenger-car dynamics in SI units.

Station refers to the rear axle along a prescribed lane. The curvature of that
lane defines kinematic-bicycle steering; the driver controls longitudinal jerk.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class VehicleSpec:
    length: float = 4.65
    width: float = 1.85
    wheelbase: float = 2.70
    rear_overhang: float = 1.00
    max_steer: float = math.radians(34)
    max_accel: float = 2.0
    service_brake: float = 3.2
    emergency_brake: float = 6.5
    max_jerk: float = 4.0
    max_lateral: float = 2.3
    friction: float = .82
    headway: float = 1.55
    standstill_gap: float = 2.0

    @property
    def nose(self):
        return self.length - self.rear_overhang


DEFAULT_SPEC = VehicleSpec()
GRAVITY = 9.81


@dataclass(frozen=True)
class VehicleState:
    s: float = 0.0  # rear-axle arc length in metres
    v: float = 0.0  # m/s
    a: float = 0.0  # m/s²


def steer_for_curvature(curvature, spec=DEFAULT_SPEC):
    """Required tire (not steering-wheel) angle in radians, with signed curvature."""
    return math.atan(spec.wheelbase * curvature)


def curve_speed_limit(curvature, spec=DEFAULT_SPEC):
    if abs(curvature) < 1e-12:
        return math.inf
    return math.sqrt(min(spec.max_lateral, spec.friction * GRAVITY) / abs(curvature))


def _advance_constant_jerk(state, jerk, dt):
    v, a = state.v, state.a
    if dt <= 0:
        return state
    end_v = v + a * dt + .5 * jerk * dt * dt
    # Contact at rest prohibits reverse travel. Integrate to the first zero
    # instead of moving for the whole time step and truncating the position.
    minimum_time = -a / jerk if jerk > 0 and a < 0 else dt
    minimum_time = min(dt, minimum_time)
    minimum_v = v + a * minimum_time + .5 * jerk * minimum_time ** 2
    contact = minimum_v < -1e-12 or end_v < 0
    if contact:
        root = math.sqrt(max(0.0, a * a - 2 * jerk * v))
        dt = 2 * v / (root - a) if root > a else 0.0
    ds = (v + (.5 * a + jerk * dt / 6) * dt) * dt
    return VehicleState(state.s + max(0.0, ds), 0.0 if contact else max(0.0, end_v),
                        0.0 if contact else a + jerk * dt)


def _brake_phases(v, a, brake, jerk):
    """Fastest stop at the chosen brake and jerk that releases the brake at rest."""
    if v <= 1e-11 and a <= 0:
        return ()
    if a < 0 and v <= a*a / (2 * jerk) + 1e-12:
        return ((-a / jerk, jerk),)
    # The signed area under the acceleration curve must be -v. A short
    # maneuver has triangular acceleration; faster starts need a plateau.
    peak = min(max(brake, -a), math.sqrt(jerk * v + .5 * a*a))
    ramp = (a + peak) / jerk
    plateau = max(0.0, (v + (a*a - 2*peak*peak) / (2*jerk)) / peak)
    return ((ramp, -jerk), (plateau, 0.0), (peak / jerk, jerk))


def _brake_motion(state, brake, jerk, dt=math.inf):
    for duration, command in _brake_phases(state.v, state.a, brake, jerk):
        if dt < duration:
            return _advance_constant_jerk(state, command, dt)
        state = _advance_constant_jerk(state, command, duration)
        dt -= duration
    return VehicleState(state.s, 0.0, 0.0)


def stopping_distance(v, a=0.0, spec=DEFAULT_SPEC):
    """Service stopping distance from the present velocity and acceleration (metres)."""
    return _brake_motion(VehicleState(0.0, v, a), spec.service_brake, spec.max_jerk).s


def _rest_at_line(state, dt, stop_distance, jerk, service, maximum, free_jerk):
    """Join the continuous jerk-limited stopping trajectory at its switching time."""
    def distance(vehicle, cap):
        return _brake_motion(vehicle, cap, jerk).s - state.s

    # Cheap lower-complexity exclusion when a line is beyond any service stop.
    # A full positive-acceleration preview followed by the brake ramp is an
    # overestimate, including if the brake must first release positive thrust.
    ramp_time = (max(0.0, state.a + jerk * dt) + service) / jerk
    vmax = state.v + max(0.0, state.a + jerk * dt) * (dt + ramp_time)
    far = vmax * (dt + ramp_time + service / jerk) + vmax*vmax/(2*service)
    if stop_distance > far + .01:
        return None

    needed = distance(state, service)
    if stop_distance <= needed + 1e-9:
        cap = service
        # A late-changing light or unexpected obstruction may need stronger
        # braking. If the available grip cannot stop in time, keep integrating
        # the actual motion; never teleport to the line or zero the speed.
        if needed > stop_distance + 1e-6 and maximum > service:
            lo, hi = service, maximum
            if distance(state, hi) > stop_distance:
                cap = hi
            else:
                for _ in range(28):
                    mid = (lo + hi) / 2
                    if distance(state, mid) > stop_distance:
                        lo = mid
                    else:
                        hi = mid
                cap = hi
        return _brake_motion(state, cap, jerk, dt)
    end = _advance_constant_jerk(state, free_jerk, dt)
    if distance(end, service) <= stop_distance:
        return None
    lo, hi = 0.0, dt
    for _ in range(26):
        mid = (lo + hi) / 2
        if distance(_advance_constant_jerk(state, free_jerk, mid), service) < stop_distance:
            lo = mid
        else:
            hi = mid
    switch = _advance_constant_jerk(state, free_jerk, hi)
    return _brake_motion(switch, service, jerk, dt - hi)


def _driver(state, desired_speed, curvature, upcoming_curves, gap, leader_speed, spec):
    v = state.v
    # Leave 7% of the lateral comfort budget for tracking a changing bend
    # between samples. The full tire friction circle is enforced separately.
    turn_margin = math.sqrt(.93)
    target = min(desired_speed, turn_margin * curve_speed_limit(curvature, spec))
    # Turn preview. A margin pays for the acceleration ramp before speed
    # reduction starts. Planning uses lower deceleration than service braking.
    reserve = 1.0 + v * .95
    for ahead, bend in upcoming_curves:
        corner_v = turn_margin * curve_speed_limit(bend, spec)
        if corner_v < target:
            target = min(target, math.sqrt(corner_v**2 +
                         2 * (spec.service_brake * .55) * max(0.0, ahead - reserve)))
    if target <= 1e-9:
        return -spec.service_brake
    # Intelligent Driver Model (Treiber, Hennecke & Helbing): the follower
    # accounts for free speed, desired time gap and relative closing speed.
    acceleration = spec.max_accel * (1 - (v / target)**4)
    if gap is not None:
        closing = v - leader_speed
        dynamic = v * spec.headway + v * closing / (2 * math.sqrt(spec.max_accel * spec.service_brake))
        desired_gap = spec.standstill_gap + max(0.0, dynamic)
        acceleration -= spec.max_accel * (desired_gap / max(.02, gap))**2
    return acceleration


def _step(state, dt, desired_speed, curvature, upcoming_curves, stop_distance,
          lead_gap, lead_speed, spec):
    lateral = state.v**2 * abs(curvature)
    grip = spec.friction * GRAVITY
    longitudinal = math.sqrt(max(0.0, grip*grip - lateral*lateral))
    maximum = min(spec.emergency_brake, longitudinal)
    service = min(spec.service_brake, maximum)
    # A standing leader defines a stationary line for our rear axle. Using the
    # stop planner there reaches the standstill gap in finite time. IDM follows
    # moving leaders and takes over again as the queue starts.
    moving_gap = lead_gap if lead_speed > 0 else None
    goal = _driver(state, desired_speed, curvature, upcoming_curves, moving_gap, lead_speed, spec)
    goal = min(spec.max_accel, longitudinal, max(-maximum, goal))
    jerk = max(-spec.max_jerk, min(spec.max_jerk, (goal - state.a) / dt))
    if lead_gap is not None and lead_speed == 0:
        gap_limit = max(0.0, lead_gap - spec.standstill_gap)
        stop_distance = gap_limit if stop_distance is None else min(stop_distance, gap_limit)
    if stop_distance is not None and service > 1e-9:
        stop = _rest_at_line(state, dt, max(0.0, stop_distance), spec.max_jerk,
                             service, maximum, jerk)
        if stop is not None:
            return stop

    # Switching on this curve releases the brake smoothly in a low-speed queue.
    # The speed controller may instead already be asking to release it faster.
    if goal < 0 and state.a < 0 and state.v <= state.a**2/(2*spec.max_jerk) + 1e-10:
        return _brake_motion(state, service, spec.max_jerk, dt)
    next_state = _advance_constant_jerk(state, jerk, dt)
    if state.v == state.a == 0.0 and goal <= 0.0:
        return state
    return next_state


def preserve_smooth_standstill(state, proposed, dt, spec=DEFAULT_SPEC):
    """Release a changing queue command before a forward-only vehicle hits zero speed.

    At acceleration a<0, releasing the brake at the fastest permitted jerk
    uses a²/(2J) of velocity. Keep this reserve even when a moving leader
    changes its mind and the old stop-line plan is replaced between ticks.
    """
    jerk = spec.max_jerk
    if proposed.a < 0 and proposed.v + 1e-10 < proposed.a**2/(2*jerk):
        # Start releasing this tick; leave the spare fraction of a tick inside
        # the viable region. Service and emergency stop plans with a smooth
        # terminal acceleration already lie on its boundary.
        if state.a < 0:
            release = min(dt, -state.a/jerk)
            released = _advance_constant_jerk(state,jerk,release)
            return _advance_constant_jerk(released,0.,dt-release)
        return state if state.v == 0 else _advance_constant_jerk(state,0.,dt)
    return proposed


def advance_vehicle(state, dt, *, desired_speed, curvature=0.0, upcoming_curves=(),
                    stop_distance=None, lead_gap=None, lead_speed=0.0, spec=DEFAULT_SPEC):
    """Advance one vehicle. All distances are metres and all speeds are m/s.

    Upcoming curves are pairs of (distance ahead, signed curvature in 1/m).
    stop_distance is remaining REAR-AXLE travel; lead_gap is bumper-to-bumper.
    Long intervals keep the supplied curvature fixed and assume constant leader
    speed; the world samples a fresh path and neighbours at every physics tick.
    """
    if not math.isfinite(dt) or dt < 0 or not math.isfinite(desired_speed) or desired_speed < 0:
        raise ValueError("Time and desired speed must be finite and nonnegative")
    if dt == 0:
        return state
    if dt <= 1/30 + 1e-12:
        return _step(state, dt, desired_speed, curvature, upcoming_curves, stop_distance,
                     lead_gap, lead_speed, spec)
    original = state
    curves = tuple(upcoming_curves)
    elapsed = 0.0
    while elapsed < dt - 1e-12:
        tick = min(1/30, dt - elapsed)
        travelled = state.s - original.s
        preview = ((max(0.0, ahead - travelled), bend) for ahead, bend in curves)
        line = None if stop_distance is None else max(0.0, stop_distance - travelled)
        gap = None if lead_gap is None else lead_gap + lead_speed * elapsed - travelled
        state = _step(state, tick, desired_speed, curvature, preview, line, gap, lead_speed, spec)
        elapsed += tick
    return state
