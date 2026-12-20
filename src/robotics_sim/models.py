"""Core data models for the robotics simulation platform."""
from __future__ import annotations

import math
from dataclasses import dataclass, field, asdict
from typing import Any


def normalize_angle(angle: float) -> float:
    """Wrap *angle* to (-pi, pi]."""
    while angle <= -math.pi:
        angle += 2 * math.pi
    while angle > math.pi:
        angle -= 2 * math.pi
    return angle


@dataclass(frozen=True)
class Vec2:
    x: float = 0.0
    y: float = 0.0

    def __add__(self, other: "Vec2") -> "Vec2":
        return Vec2(self.x + other.x, self.y + other.y)

    def __sub__(self, other: "Vec2") -> "Vec2":
        return Vec2(self.x - other.x, self.y - other.y)

    def __mul__(self, scalar: float) -> "Vec2":
        return Vec2(self.x * scalar, self.y * scalar)

    __rmul__ = __mul__

    def dot(self, other: "Vec2") -> float:
        return self.x * other.x + self.y * other.y

    def cross(self, other: "Vec2") -> float:
        return self.x * other.y - self.y * other.x

    def length(self) -> float:
        return math.hypot(self.x, self.y)

    def distance_to(self, other: "Vec2") -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def normalized(self) -> "Vec2":
        n = self.length()
        if n == 0:
            return Vec2(0.0, 0.0)
        return Vec2(self.x / n, self.y / n)

    def angle(self) -> float:
        return math.atan2(self.y, self.x)

    def rotated(self, angle: float) -> "Vec2":
        c, s = math.cos(angle), math.sin(angle)
        return Vec2(self.x * c - self.y * s, self.x * s + self.y * c)

    def to_dict(self) -> dict[str, float]:
        return {"x": self.x, "y": self.y}

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Vec2":
        return cls(float(data["x"]), float(data["y"]))


@dataclass(frozen=True)
class Pose:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0

    @property
    def position(self) -> Vec2:
        return Vec2(self.x, self.y)

    def distance_to(self, other: "Pose") -> float:
        return math.hypot(self.x - other.x, self.y - other.y)

    def heading_error_to(self, target: Vec2) -> float:
        desired = math.atan2(target.y - self.y, target.x - self.x)
        return normalize_angle(desired - self.theta)

    def to_dict(self) -> dict[str, float]:
        return {"x": self.x, "y": self.y, "theta": self.theta}

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Pose":
        return cls(float(data["x"]), float(data["y"]), float(data.get("theta", 0.0)))


@dataclass(frozen=True)
class RobotSpec:
    name: str = "rover"
    radius: float = 0.25
    wheel_base: float = 0.4
    max_linear_speed: float = 1.0
    max_angular_speed: float = 2.0
    max_acceleration: float = 1.5
    lidar_range: float = 6.0
    lidar_beams: int = 36
    camera_fov: float = 1.2  # radians
    camera_range: float = 8.0
    battery_capacity: float = 100.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "RobotSpec":
        known = {k: v for k, v in data.items() if k in cls.__dataclass_fields__}
        return cls(**known)


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    radius: float = 0.5
    kind: str = "circle"  # circle | box (box uses radius as half-extent)
    label: str = ""

    @property
    def center(self) -> Vec2:
        return Vec2(self.x, self.y)

    def contains(self, point: Vec2, margin: float = 0.0) -> bool:
        if self.kind == "box":
            return (abs(point.x - self.x) <= self.radius + margin
                    and abs(point.y - self.y) <= self.radius + margin)
        return point.distance_to(self.center) <= self.radius + margin

    def clearance(self, point: Vec2) -> float:
        """Signed distance from *point* to the obstacle surface."""
        if self.kind == "box":
            dx = max(abs(point.x - self.x) - self.radius, 0.0)
            dy = max(abs(point.y - self.y) - self.radius, 0.0)
            outside = math.hypot(dx, dy)
            if outside > 0:
                return outside
            return -min(self.radius - abs(point.x - self.x),
                        self.radius - abs(point.y - self.y))
        return point.distance_to(self.center) - self.radius

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "Obstacle":
        return cls(float(data["x"]), float(data["y"]),
                   float(data.get("radius", 0.5)), str(data.get("kind", "circle")),
                   str(data.get("label", "")))


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    speed: float | None = None
    label: str = ""

    @property
    def position(self) -> Vec2:
        return Vec2(self.x, self.y)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class Command:
    linear: float = 0.0
    angular: float = 0.0

    def clamped(self, spec: RobotSpec) -> "Command":
        return Command(
            max(-spec.max_linear_speed, min(spec.max_linear_speed, self.linear)),
            max(-spec.max_angular_speed, min(spec.max_angular_speed, self.angular)),
        )


@dataclass
class RobotState:
    pose: Pose = field(default_factory=Pose)
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0
    battery: float = 100.0
    distance_travelled: float = 0.0
    collisions: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "pose": self.pose.to_dict(),
            "linear_velocity": self.linear_velocity,
            "angular_velocity": self.angular_velocity,
            "battery": self.battery,
            "distance_travelled": self.distance_travelled,
            "collisions": self.collisions,
        }


@dataclass(frozen=True)
class SimConfig:
    dt: float = 0.1
    max_steps: int = 1000
    goal_tolerance: float = 0.35
    seed: int = 42
    controller: str = "pure_pursuit"
    planner: str = "astar"
    stop_on_collision: bool = False
    battery_drain_per_meter: float = 0.05

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "SimConfig":
        known = {k: v for k, v in data.items() if k in cls.__dataclass_fields__}
        return cls(**known)
