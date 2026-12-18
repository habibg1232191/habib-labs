"""Planar geometry and discrete PID. Angles are in radians."""

from dataclasses import dataclass
from math import atan2, cos, dist, isfinite, pi, sin


def clip(value, low, high):
    return min(high, max(low, value))


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


@dataclass(frozen=True)
class PIDConfig:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    clamp: float = 1.0
    angular: bool = False
    inverted: bool = False

    def validate(self):
        if not all(isfinite(gain) and gain >= 0 for gain in (self.kp, self.ki, self.kd)):
            raise ValueError('kp, ki and kd must be finite and nonnegative')
        if not isfinite(self.clamp) or self.clamp <= 0:
            raise ValueError('clamp must be finite and positive')


class PID:
    def __init__(self):
        self.reset()

    def reset(self):
        self.integral_term = 0.0
        self.last_error = 0.0
        self.last_time = None

    def update(self, setpoint, state, time, config):
        error = (state - setpoint) if config.inverted else (setpoint - state)
        if config.angular:
            error = wrap(error)

        dt = time - self.last_time if self.last_time is not None else 0.0
        if dt < 0 or dt > 1.0:
            self.reset()
            dt = 0.0
        delta_error = error - self.last_error
        if config.angular:
            delta_error = wrap(delta_error)

        derivative = delta_error / dt if dt > 0 else 0.0
        pd = config.kp * error + config.kd * derivative
        increment = config.ki * error * dt
        candidate = clip(self.integral_term + increment, -config.clamp, config.clamp)
        if abs(pd + candidate) <= config.clamp or (pd + candidate) * increment <= 0:
            self.integral_term = candidate

        self.last_error = error
        self.last_time = time
        return clip(pd + self.integral_term, -config.clamp, config.clamp)


SIDES = 6
TURN = 2 * pi / SIDES


def hexagon(origin, heading, side):
    x, y = origin
    vertices = [origin]
    for leg in range(SIDES - 1):
        angle = heading + leg * TURN
        x += side * cos(angle)
        y += side * sin(angle)
        vertices.append((x, y))
    return (*vertices, origin)


@dataclass(frozen=True)
class Leg:
    start: tuple
    end: tuple

    def track(self, point, lookahead):
        dx, dy = self.end[0] - self.start[0], self.end[1] - self.start[1]
        length = dist(self.start, self.end)
        ux, uy = dx / length, dy / length
        rx, ry = point[0] - self.start[0], point[1] - self.start[1]
        along = rx * ux + ry * uy
        cross = -rx * uy + ry * ux
        target_along = clip(along + lookahead, 0.0, length)
        heading = atan2(self.start[1] + uy * target_along - point[1],
                        self.start[0] + ux * target_along - point[0])
        distance_to_segment = dist((along, cross), (clip(along, 0.0, length), 0.0))
        return heading, cross, distance_to_segment
