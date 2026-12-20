"""Sensor models: lidar ray-casting, camera FOV, IMU with seeded noise."""
from __future__ import annotations

import math
import random
from dataclasses import dataclass

from .environment import World
from .geometry import angle_difference, ray_box_distance, ray_circle_distance
from .models import Pose, RobotSpec, Vec2


@dataclass(frozen=True)
class LidarScan:
    ranges: tuple[float, ...]
    angles: tuple[float, ...]
    max_range: float

    @property
    def min_range(self) -> float:
        return min(self.ranges) if self.ranges else self.max_range

    @property
    def min_angle(self) -> float:
        if not self.ranges:
            return 0.0
        return self.angles[self.ranges.index(min(self.ranges))]

    def obstacle_ahead(self, threshold: float = 0.8, cone: float = 0.5) -> bool:
        return any(r < threshold for r, a in zip(self.ranges, self.angles)
                   if abs(angle_difference(a, 0.0)) <= cone)

    def to_dict(self) -> dict:
        return {"ranges": list(self.ranges), "angles": list(self.angles),
                "max_range": self.max_range, "min_range": self.min_range}


def cast_ray(world: World, origin: Vec2, angle: float, max_range: float) -> float:
    direction = Vec2(math.cos(angle), math.sin(angle))
    best = max_range
    # Walls
    for num, den in ((world.width - origin.x, direction.x), (-origin.x, direction.x),
                     (world.height - origin.y, direction.y), (-origin.y, direction.y)):
        if abs(den) > 1e-12:
            t = num / den
            if 0 <= t < best:
                hit = origin + direction * t
                if -1e-6 <= hit.x <= world.width + 1e-6 and -1e-6 <= hit.y <= world.height + 1e-6:
                    best = t
    for obs in world.obstacles:
        if obs.kind == "box":
            t = ray_box_distance(origin, direction, obs.center, obs.radius)
        else:
            t = ray_circle_distance(origin, direction, obs.center, obs.radius)
        if t is not None and t < best:
            best = t
    return best


def lidar_scan(world: World, pose: Pose, spec: RobotSpec,
               noise_std: float = 0.0, rng: random.Random | None = None) -> LidarScan:
    angles, ranges = [], []
    for i in range(spec.lidar_beams):
        rel = -math.pi + 2 * math.pi * i / max(1, spec.lidar_beams)
        dist = cast_ray(world, pose.position, pose.theta + rel, spec.lidar_range)
        if noise_std > 0 and rng is not None and dist < spec.lidar_range:
            dist = max(0.0, dist + rng.gauss(0.0, noise_std))
        angles.append(rel)
        ranges.append(round(dist, 6))
    return LidarScan(tuple(ranges), tuple(angles), spec.lidar_range)


@dataclass(frozen=True)
class CameraDetection:
    label: str
    distance: float
    bearing: float  # relative to heading
    x: float
    y: float


def camera_detections(world: World, pose: Pose, spec: RobotSpec) -> list[CameraDetection]:
    out = []
    for obs in world.obstacles:
        rel = angle_difference(math.atan2(obs.y - pose.y, obs.x - pose.x), pose.theta)
        dist = pose.position.distance_to(obs.center)
        if abs(rel) <= spec.camera_fov / 2 and dist <= spec.camera_range:
            out.append(CameraDetection(obs.label or obs.kind, dist, rel, obs.x, obs.y))
    # Goal marker is detectable too.
    rel = angle_difference(math.atan2(world.goal.y - pose.y, world.goal.x - pose.x), pose.theta)
    dist = pose.position.distance_to(world.goal.position)
    if abs(rel) <= spec.camera_fov / 2 and dist <= spec.camera_range:
        out.append(CameraDetection("goal", dist, rel, world.goal.x, world.goal.y))
    return sorted(out, key=lambda d: d.distance)


@dataclass(frozen=True)
class ImuReading:
    yaw: float
    angular_velocity: float
    linear_acceleration: float


class Imu:
    def __init__(self, seed: int = 42, noise_std: float = 0.001):
        self._rng = random.Random(seed)
        self.noise_std = noise_std
        self._prev_velocity = 0.0

    def read(self, pose: Pose, linear_velocity: float,
             angular_velocity: float, dt: float) -> ImuReading:
        accel = (linear_velocity - self._prev_velocity) / dt if dt > 0 else 0.0
        self._prev_velocity = linear_velocity
        n = lambda: self._rng.gauss(0.0, self.noise_std) if self.noise_std else 0.0
        return ImuReading(pose.theta + n(), angular_velocity + n(), accel + n())
