"""Trajectory planning: smoothing, resampling, speed profiles, shortcuts."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .environment import World
from .geometry import segment_circle_intersects
from .models import Vec2, Waypoint


def path_length(points) -> float:
    return sum(a.distance_to(b) for a, b in zip(points, points[1:]))


def smooth_path(points, iterations: int = 2, weight: float = 0.25) -> list[Vec2]:
    """Chaikin-style corner cutting; endpoints preserved."""
    pts = list(points)
    for _ in range(iterations):
        if len(pts) < 3:
            break
        out = [pts[0]]
        for a, b in zip(pts, pts[1:]):
            out.append(Vec2(a.x + (b.x - a.x) * weight, a.y + (b.y - a.y) * weight))
            out.append(Vec2(a.x + (b.x - a.x) * (1 - weight),
                            a.y + (b.y - a.y) * (1 - weight)))
        out.append(pts[-1])
        pts = out
    return pts


def shortcut_path(points, world: World, robot_radius: float = 0.25) -> list[Vec2]:
    """Greedy line-of-sight shortcutting against world obstacles."""
    if len(points) < 3:
        return list(points)

    def clear(a: Vec2, b: Vec2) -> bool:
        steps = max(2, int(a.distance_to(b) / 0.1))
        for i in range(steps + 1):
            t = i / steps
            p = Vec2(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t)
            if not world.is_free(p, robot_radius):
                return False
        return True

    out = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not clear(points[i], points[j]):
            j -= 1
        out.append(points[j])
        i = j
    return out


def resample_path(points, spacing: float = 0.5) -> list[Vec2]:
    if spacing <= 0:
        raise ValueError("spacing must be positive")
    if len(points) < 2:
        return list(points)
    out = [points[0]]
    carry = 0.0
    for a, b in zip(points, points[1:]):
        seg = a.distance_to(b)
        dist = spacing - carry
        while dist <= seg:
            t = dist / seg if seg else 0
            out.append(Vec2(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t))
            dist += spacing
        carry = (carry + seg) % spacing
    if out[-1] != points[-1]:
        out.append(points[-1])
    return out


@dataclass(frozen=True)
class TrajectoryPoint:
    x: float
    y: float
    speed: float
    time: float
    heading: float


def build_trajectory(points, max_speed: float = 1.0,
                     acceleration: float = 0.8) -> list[TrajectoryPoint]:
    """Trapezoidal-ish speed profile: ramp up, cruise, ramp down to stop."""
    if len(points) < 2:
        return [TrajectoryPoint(p.x, p.y, 0.0, 0.0, 0.0) for p in points]
    total = path_length(points)
    out, travelled, time = [], 0.0, 0.0
    prev_speed = 0.0
    for i, p in enumerate(points):
        if i:
            travelled += points[i - 1].distance_to(p)
        remaining = total - travelled
        v_up = math.sqrt(2 * acceleration * travelled) if travelled else 0.0
        v_down = math.sqrt(2 * acceleration * remaining) if remaining else 0.0
        speed = min(max_speed, max(v_up, 0.05), max(v_down, 0.0)) if i else 0.0
        if i == len(points) - 1:
            speed = 0.0
        if i:
            seg = points[i - 1].distance_to(p)
            avg = max(0.05, (prev_speed + speed) / 2)
            time += seg / avg
        heading = (math.atan2(points[min(i + 1, len(points) - 1)].y - p.y,
                              points[min(i + 1, len(points) - 1)].x - p.x)
                   if i < len(points) - 1 else out[-1].heading if out else 0.0)
        out.append(TrajectoryPoint(p.x, p.y, round(speed, 6), round(time, 6), heading))
        prev_speed = speed
    return out


def waypoints_from_path(points, speed: float | None = None) -> list[Waypoint]:
    return [Waypoint(p.x, p.y, speed, f"wp{i}") for i, p in enumerate(points)]


def curvature(points) -> list[float]:
    """Discrete curvature at interior points (1/radius)."""
    out = []
    for a, b, c in zip(points, points[1:], points[2:]):
        area2 = abs((b - a).cross(c - a))
        denom = a.distance_to(b) * b.distance_to(c) * c.distance_to(a)
        out.append(2 * area2 / denom if denom else 0.0)
    return out
