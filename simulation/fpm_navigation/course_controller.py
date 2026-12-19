"""World-frame course path to bounded body-frame velocity commands; no Isaac imports."""
import json
import math
from pathlib import Path


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


class CourseController:
    def __init__(self, route, speed=0.3, direction='CCW', stair_speed=0.15, endpoint_tolerance=0.15, turn_speed=0.6):
        if not 0 < speed <= 1.0 or not 0 < stair_speed <= speed:
            raise ValueError('Require 0 < stair_speed <= speed <= 1.0 m/s')
        if not math.isfinite(turn_speed) or not 0 < turn_speed <= 1.0:
            raise ValueError('Require 0 < turn_speed <= 1.0 rad/s')
        self.turn_speed = turn_speed
        data = json.loads(Path(route).read_text())
        if data.get('frame') != 'world' or data.get('units') != 'metres':
            raise ValueError('Expected world-frame route in metres')
        self.segments = [dict(s) for s in data['segments']]
        if direction == 'CW':
            self.segments = [dict(s, start_xy=s['end_xy'], end_xy=s['start_xy']) for s in reversed(self.segments)]
        elif direction != 'CCW':
            raise ValueError('Direction must be CCW or CW')
        if not self.segments:
            raise ValueError('Empty course route')
        previous = data['start_xy']
        self.lengths = []
        for segment in self.segments:
            a, b = segment['start_xy'], segment['end_xy']
            if len(a) != 2 or len(b) != 2 or not all(math.isfinite(v) for v in (*a, *b)):
                raise ValueError('Invalid route coordinates')
            if math.dist(previous, a) > 1e-6 or math.dist(a, b) <= 0:
                raise ValueError('Disconnected or zero-length route segment')
            self.lengths.append(math.dist(a, b))
            previous = b
        if not 0 < endpoint_tolerance <= 0.15:
            raise ValueError('Endpoint tolerance must be in (0, .15]')
        self.endpoint_tolerance = endpoint_tolerance
        self.speed, self.stair_speed = speed, stair_speed
        self.index = 0
        self.turning = True
        self.previous_command = (0.0, 0.0, 0.0)
        self.segment_started = None
        self.best_remaining = math.inf
        self.last_progress = None
        self.completed = False

    def update(self, x, y, yaw, time_s, dt):
        if not all(math.isfinite(v) for v in (x, y, yaw, time_s, dt)) or dt <= 0:
            raise ValueError('Nonfinite pose/time or invalid timestep')
        while self.index < len(self.segments):
            s = self.segments[self.index]
            if math.hypot(s['end_xy'][0]-x, s['end_xy'][1]-y) > self.endpoint_tolerance:
                break
            self.index += 1
            self.turning = True
            self.segment_started = None
            self.best_remaining = math.inf
        if self.index == len(self.segments):
            self.completed = True
            self.previous_command = (0.0, 0.0, 0.0)
            return self.previous_command, {'phase': 'complete', 'segment': '', 'cross_track_m': 0.0, 'remaining_m': 0.0, 'progress_m': sum(self.lengths)}
        s = self.segments[self.index]
        ax, ay = s['start_xy']; bx, by = s['end_xy']
        length = self.lengths[self.index]
        tx, ty = (bx-ax)/length, (by-ay)/length
        along = (x-ax)*tx + (y-ay)*ty
        cross = -(x-ax)*ty + (y-ay)*tx
        remaining = math.hypot(bx-x, by-y)
        speed = self.stair_speed if 'stairs' in s['condition'] else self.speed
        if self.segment_started is None:
            self.segment_started = self.last_progress = time_s
        if remaining < self.best_remaining - 0.02:
            self.best_remaining, self.last_progress = remaining, time_s
        if time_s-self.segment_started > 4*length/speed + 45:
            raise RuntimeError(f'Segment {s["id"]} timed out')
        if time_s-self.last_progress > 30:
            raise RuntimeError(f'No route progress for 30 s on {s["id"]}')
        if abs(cross) > 0.75:
            raise RuntimeError(f'Cross-track error {cross:.3f} m exceeds 0.75 m')
        heading_error = wrap(math.atan2(ty, tx)-yaw)
        if abs(heading_error) > math.radians(45):
            self.turning = True
        if self.turning and abs(heading_error) <= math.radians(10):
            self.turning = False
        target_along = min(length, max(0.0, along) + 0.45)
        ex, ey = ax+tx*target_along-x, ay+ty*target_along-y
        vx = math.cos(yaw)*ex + math.sin(yaw)*ey
        vy = -math.sin(yaw)*ex + math.cos(yaw)*ey
        norm = math.hypot(vx, vy)
        limit = min(speed, remaining)
        if self.index == len(self.segments) - 1 and s['id'] == 'H':
            # Keep enough command to maintain gait on the final approach.
            # Arrival, turning and acceleration limits are applied as before.
            limit = min(speed, max(remaining, 0.22))
        if norm > 0:
            vx, vy = vx*limit/norm, vy*limit/norm
        if self.turning:
            vx = vy = 0.0
        desired = (clamp(vx, -1, 1), clamp(vy, -.5, .5), clamp(1.5*heading_error, -self.turn_speed, self.turn_speed))
        acceleration = (0.5, 0.5, 1.0)
        command = tuple(old+clamp(new-old, -rate*dt, rate*dt)
                        for old, new, rate in zip(self.previous_command, desired, acceleration))
        self.previous_command = command
        return command, {'phase': 'turn' if self.turning else 'follow', 'segment': s['id'],
                         'cross_track_m': cross, 'remaining_m': remaining,
                         'progress_m': sum(self.lengths[:self.index])+clamp(along, 0, length)}
