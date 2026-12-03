"""Reacquire the track and regulate autonomous driving speed in the 2D simulator."""
import math


class LineEntryController:
    LOST_LIMIT = 30
    LOOK_AHEAD = 45.0
    JOIN_SPEED = 1.0
    LOST_LINE_SPEED = 2.0
    CURVE_SPEED = 8.0
    ALIGNED_SAMPLES = 3

    def __init__(self):
        self.mode = "follow"
        self.lost_frames = 0
        self.aligned_frames = 0
        self.turn_degrees = 0.0
        self.curve_limited = False

    @property
    def message(self):
        if self.mode == "stopped":
            return "LINE LOST: STOPPED - R: reset"
        if self.mode == "approach":
            return "JOIN: approaching line"
        if self.mode == "turn":
            return "JOIN: turning right"
        if self.lost_frames:
            return f"LINE NOT SEEN: {self.lost_frames}/{self.LOST_LIMIT}"
        if self.curve_limited:
            return f"CURVE: {self.CURVE_SPEED:g} px/frame"
        return ""

    def _stop(self, car):
        self.mode = "stopped"
        car.speed = 0.0
        return 0.0

    def _move_with_limit(self, car, steer, limit):
        # The keyboard controls the requested speed; limit it only for this step.
        requested_speed = car.speed
        if requested_speed > 0:
            car.speed = min(requested_speed, limit)
            try:
                car.move(steer)
            finally:
                car.speed = requested_speed
        return steer

    def _ahead_on_line(self, car, track, on_line):
        rad = math.radians(car.heading)
        x = car.x + self.LOOK_AHEAD * math.cos(rad)
        y = car.y + self.LOOK_AHEAD * math.sin(rad)
        return on_line(track, x, y)

    def drive(self, car, track, readings, steer, autopilot, on_line):
        """Apply one simulation step; return the steering command actually used."""
        self.curve_limited = False
        if self.mode == "stopped":
            return self._stop(car)
        if not autopilot:
            self.mode = "follow"
            self.lost_frames = 0
            car.move(steer)
            return steer

        seen = any(readings)
        both_on_line = seen and all(readings)
        self.lost_frames = 0 if seen else self.lost_frames + 1
        if self.lost_frames >= self.LOST_LIMIT:
            return self._stop(car)

        center = on_line(track, car.x, car.y)
        if self.mode == "follow" and not center and both_on_line:
            # Both forward probes met the strip while the car was still outside.
            self.mode = "approach"

        if self.mode == "approach":
            if not center:
                return self._move_with_limit(car, 0.0, self.JOIN_SPEED)
            if seen and self._ahead_on_line(car, track, on_line):
                self.mode = "follow"
            else:
                self.mode = "turn"
                self.aligned_frames = 0
                self.turn_degrees = 0.0

        if self.mode == "turn":
            ahead = self._ahead_on_line(car, track, on_line)
            self.aligned_frames = self.aligned_frames + 1 if center and ahead and seen else 0
            if self.aligned_frames >= self.ALIGNED_SAMPLES:
                self.mode = "follow"
            elif self.turn_degrees >= 180:
                return self._stop(car)
            else:
                # Either direction is possible in a symmetric entry. Choose right.
                before = car.heading
                applied = self._move_with_limit(car, 1.0, self.JOIN_SPEED)
                self.turn_degrees += abs((car.heading - before + 180) % 360 - 180)
                return applied

        if not seen and car.speed > self.LOST_LINE_SPEED:
            return self._move_with_limit(car, steer, self.LOST_LINE_SPEED)
        if car.speed > self.CURVE_SPEED and (
            not both_on_line or not self._ahead_on_line(car, track, on_line)
        ):
            self.curve_limited = True
            return self._move_with_limit(car, steer, self.CURVE_SPEED)
        car.move(steer)
        return steer
