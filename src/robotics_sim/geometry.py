"""2-D geometry helpers: angles, intersections, transforms, polygons."""
from __future__ import annotations

import math

from .models import Pose, Vec2, normalize_angle

__all__ = [
    "normalize_angle", "angle_difference", "lerp", "clamp",
    "point_segment_distance", "segment_circle_intersects",
    "ray_circle_distance", "ray_box_distance", "segments_intersect",
    "polygon_area", "point_in_polygon", "transform_point",
    "inverse_transform_point", "bearing", "interpolate_pose",
]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def angle_difference(a: float, b: float) -> float:
    """Smallest signed rotation from *b* to *a*."""
    return normalize_angle(a - b)


def bearing(origin: Vec2, target: Vec2) -> float:
    return math.atan2(target.y - origin.y, target.x - origin.x)


def point_segment_distance(point: Vec2, a: Vec2, b: Vec2) -> float:
    ab = b - a
    denom = ab.dot(ab)
    if denom == 0:
        return point.distance_to(a)
    t = clamp((point - a).dot(ab) / denom, 0.0, 1.0)
    return point.distance_to(a + ab * t)


def segment_circle_intersects(a: Vec2, b: Vec2, center: Vec2, radius: float) -> bool:
    return point_segment_distance(center, a, b) <= radius


def ray_circle_distance(origin: Vec2, direction: Vec2, center: Vec2,
                        radius: float) -> float | None:
    """Distance along unit *direction* to a circle, or None."""
    oc = origin - center
    b = oc.dot(direction)
    c = oc.dot(oc) - radius * radius
    disc = b * b - c
    if disc < 0:
        return None
    root = math.sqrt(disc)
    for t in (-b - root, -b + root):
        if t >= 0:
            return t
    return None


def ray_box_distance(origin: Vec2, direction: Vec2, center: Vec2,
                     half: float) -> float | None:
    """Slab-method ray vs axis-aligned box (half-extent *half*)."""
    t_min, t_max = 0.0, math.inf
    for o, d, c in ((origin.x, direction.x, center.x),
                    (origin.y, direction.y, center.y)):
        lo, hi = c - half, c + half
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        if t1 > t2:
            t1, t2 = t2, t1
        t_min, t_max = max(t_min, t1), min(t_max, t2)
        if t_min > t_max:
            return None
    return t_min if t_max >= 0 else None


def _orientation(a: Vec2, b: Vec2, c: Vec2) -> float:
    return (b - a).cross(c - a)


def segments_intersect(p1: Vec2, p2: Vec2, p3: Vec2, p4: Vec2) -> bool:
    d1 = _orientation(p3, p4, p1)
    d2 = _orientation(p3, p4, p2)
    d3 = _orientation(p1, p2, p3)
    d4 = _orientation(p1, p2, p4)
    return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))


def polygon_area(points: list[Vec2]) -> float:
    total = 0.0
    for i, p in enumerate(points):
        q = points[(i + 1) % len(points)]
        total += p.x * q.y - q.x * p.y
    return total / 2.0


def point_in_polygon(point: Vec2, polygon: list[Vec2]) -> bool:
    inside = False
    n = len(polygon)
    for i in range(n):
        a, b = polygon[i], polygon[(i + 1) % n]
        if (a.y > point.y) != (b.y > point.y):
            x_at = a.x + (point.y - a.y) * (b.x - a.x) / (b.y - a.y)
            if point.x < x_at:
                inside = not inside
    return inside


def transform_point(pose: Pose, local: Vec2) -> Vec2:
    """Robot-frame point -> world frame."""
    return pose.position + local.rotated(pose.theta)


def inverse_transform_point(pose: Pose, world: Vec2) -> Vec2:
    """World-frame point -> robot frame."""
    return (world - pose.position).rotated(-pose.theta)


def interpolate_pose(a: Pose, b: Pose, t: float) -> Pose:
    return Pose(lerp(a.x, b.x, t), lerp(a.y, b.y, t),
                normalize_angle(a.theta + angle_difference(b.theta, a.theta) * t))
