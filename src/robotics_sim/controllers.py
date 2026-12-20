"""Controllers: PID, go-to-goal, pure-pursuit, obstacle avoidance."""
from __future__ import annotations

import math

from .geometry import clamp
from .models import Command, Pose, RobotSpec, Vec2, normalize_angle
from .sensors import LidarScan


class PID:
    def __init__(self, kp: float = 1.0, ki: float = 0.0, kd: float = 0.0,
                 output_limit: float | None = None):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.output_limit = output_limit
        self._integral = 0.0
        self._prev_error: float | None = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None

    def update(self, error: float, dt: float) -> float:
        if dt <= 0:
            raise ValueError("dt must be positive")
        self._integral += error * dt
        derivative = 0.0 if self._prev_error is None else (error - self._prev_error) / dt
        self._prev_error = error
        out = self.kp * error + self.ki * self._integral + self.kd * derivative
        if self.output_limit is not None:
            out = clamp(out, -self.output_limit, self.output_limit)
        return out


class GoToGoal:
    """Proportional heading + distance controller toward a single target."""

    def __init__(self, spec: RobotSpec, kp_linear: float = 0.8, kp_angular: float = 2.0):
        self.spec, self.kp_linear, self.kp_angular = spec, kp_linear, kp_angular

    def command(self, pose: Pose, target: Vec2) -> Command:
        dist = pose.position.distance_to(target)
        heading = pose.heading_error_to(target)
        angular = clamp(self.kp_angular * heading,
                        -self.spec.max_angular_speed, self.spec.max_angular_speed)
        # Slow down when badly misaligned; stop to turn beyond ~100 degrees.
        alignment = max(0.0, math.cos(heading))
        linear = clamp(self.kp_linear * dist, 0.0, self.spec.max_linear_speed) * alignment
        return Command(linear, angular)


class PurePursuit:
    """Track a polyline path with a lookahead point."""

    def __init__(self, spec: RobotSpec, lookahead: float = 0.8,
                 kp_angular: float = 2.5):
        self.spec, self.lookahead, self.kp_angular = spec, lookahead, kp_angular
        self._index = 0

    def reset(self) -> None:
        self._index = 0

    @property
    def progress_index(self) -> int:
        return self._index

    def _lookahead_point(self, pose: Pose, path: list[Vec2] | tuple[Vec2, ...]) -> Vec2:
        # Advance past waypoints we are already close to.
        while (self._index < len(path) - 1
               and pose.position.distance_to(path[self._index]) < self.lookahead * 0.6):
            self._index += 1
        for i in range(self._index, len(path)):
            if pose.position.distance_to(path[i]) >= self.lookahead:
                self._index = i
                return path[i]
        return path[-1]

    def command(self, pose: Pose, path) -> Command:
        if not path:
            return Command(0.0, 0.0)
        target = self._lookahead_point(pose, path)
        final_dist = pose.position.distance_to(path[-1])
        heading = pose.heading_error_to(target)
        angular = clamp(self.kp_angular * heading,
                        -self.spec.max_angular_speed, self.spec.max_angular_speed)
        speed = self.spec.max_linear_speed * max(0.15, math.cos(heading))
        if final_dist < 1.0:
            speed = min(speed, max(0.12, 0.6 * final_dist))
        return Command(speed, angular)


def avoidance_command(command: Command, scan: LidarScan,
                      spec: RobotSpec) -> Command:
    """Steer away from the closest lidar return when it is very near."""
    if scan.min_range >= 0.7:
        return command
    # Turn away from the obstacle side; slow proportionally to closeness.
    turn = -math.copysign(spec.max_angular_speed * 0.8, scan.min_angle or 1.0)
    if abs(normalize_angle(scan.min_angle)) > 2.5:
        return command  # obstacle behind us
    slow = clamp(scan.min_range / 0.7, 0.1, 1.0)
    return Command(command.linear * slow, clamp(command.angular + turn,
                                                -spec.max_angular_speed,
                                                spec.max_angular_speed))
