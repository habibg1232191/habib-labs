"""Hexagon guidance and vertex transitions, independent of ROS transport."""

from dataclasses import dataclass
from math import copysign, cos, degrees, dist, hypot, isfinite, radians, sin, sqrt

from .control import Leg, TURN, clip, hexagon, wrap


@dataclass(frozen=True)
class RouteConfig:
    side_length: float = 2.0
    lookahead: float = 0.85
    position_tolerance: float = 0.22
    heading_tolerance_deg: float = 4.0
    cruise_speed: float = 0.55
    settle_time: float = 0.60
    leg_timeout: float = 90.0
    turn_timeout: float = 60.0
    limit_x: float = 11.75
    limit_y: float = 4.4
    baseline_effort: float = 1.0

    def validate(self):
        if not all(isfinite(value) and value > 0 for value in vars(self).values()):
            raise ValueError('All route settings must be finite and positive')
        if self.side_length <= 2 * self.position_tolerance or self.heading_tolerance_deg >= 30:
            raise ValueError('Invalid side length or arrival tolerance')
        if self.baseline_effort > 2.0:
            raise ValueError('baseline_effort must be at most 2.0')


@dataclass(frozen=True)
class State:
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    yaw_rate: float

    @property
    def point(self):
        return self.x, self.y

    @property
    def speed(self):
        return hypot(self.vx, self.vy)

    @property
    def surge(self):
        return self.vx * cos(self.yaw) + self.vy * sin(self.yaw)


@dataclass(frozen=True)
class Guidance:
    heading: float
    cross_track: float
    segment_error: float
    vertex_error: float
    surge_command: float


class Mission:
    def __init__(self, state, now, config):
        self.config = config
        self.vertices = hexagon(state.point, state.yaw, config.side_length)
        if not all(self.inside(point) for point in self.vertices):
            raise ValueError('Hexagon exceeds configured pool limits')
        self.legs = [Leg(a, b) for a, b in zip(self.vertices, self.vertices[1:])]
        self.initial_yaw = state.yaw
        self.start_time = now
        self.phase_start = now
        self.leg_index = 0
        self.phase = 'leg'
        self.settle_since = None
        self.arrival = state.point
        self.last_point = state.point
        self.leg_distance = 0.0
        self.turn_start_yaw = state.yaw

    def inside(self, point):
        return abs(point[0]) <= self.config.limit_x and abs(point[1]) <= self.config.limit_y

    def guidance(self, state):
        leg = self.legs[self.leg_index]
        heading, cross, distance = leg.track(state.point, self.config.lookahead)
        remaining = dist(state.point, leg.end)
        surge = 0.0
        if self.phase == 'turn':
            heading = wrap(self.initial_yaw + (self.leg_index + 1) * TURN)
        elif remaining > self.config.position_tolerance:
            alignment = max(0.0, cos(wrap(heading - state.yaw)))
            target_speed = min(self.config.cruise_speed, 0.8 * remaining) * alignment ** 2
            speed_error = target_speed - state.surge
            surge = clip(copysign(sqrt(abs(speed_error)), speed_error), -0.5, 0.85)
        else:
            heading = wrap(self.initial_yaw + self.leg_index * TURN)
        return Guidance(heading, cross, distance, remaining, surge)

    def advance(self, state, guidance, now):
        """Return event metrics when a leg or turn finishes."""
        if self.phase == 'leg':
            self.leg_distance += dist(self.last_point, state.point)
            self.last_point = state.point
            settled = guidance.vertex_error <= self.config.position_tolerance and state.speed <= 0.14
        else:
            settled = (abs(wrap(guidance.heading - state.yaw))
                       <= radians(self.config.heading_tolerance_deg)
                       and abs(state.yaw_rate) <= 0.075 and state.speed <= 0.14)

        if not settled:
            self.settle_since = None
            return {}
        if self.settle_since is None:
            self.settle_since = now
        if now - self.settle_since < self.config.settle_time:
            return {}

        self.settle_since = None
        self.phase_start = now
        if self.phase == 'leg':
            metrics = {
                'event': 'leg_end',
                'side_chord_m': dist(self.arrival, state.point),
                'side_travel_m': self.leg_distance,
            }
            self.arrival = state.point
            self.turn_start_yaw = state.yaw
            self.phase = 'turn'
            return metrics

        metrics = {
            'event': 'turn_end',
            'turn_deg': degrees(wrap(state.yaw - self.turn_start_yaw)),
        }
        if self.leg_index == len(self.legs) - 1:
            metrics['closure_m'] = dist(state.point, self.vertices[0])
            self.phase = 'done'
        else:
            self.leg_index += 1
            self.phase = 'leg'
            self.leg_distance = 0.0
            self.last_point = state.point
        return metrics
