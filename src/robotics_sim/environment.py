"""Bounded 2-D world with obstacles and an occupancy grid."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from .models import Obstacle, Pose, Vec2


@dataclass
class World:
    name: str = "world"
    width: float = 20.0
    height: float = 20.0
    obstacles: list[Obstacle] = field(default_factory=list)
    start: Pose = field(default_factory=lambda: Pose(1.0, 1.0, 0.0))
    goal: Pose = field(default_factory=lambda: Pose(18.0, 18.0, 0.0))
    description: str = ""

    def in_bounds(self, point: Vec2, margin: float = 0.0) -> bool:
        return (margin <= point.x <= self.width - margin
                and margin <= point.y <= self.height - margin)

    def is_free(self, point: Vec2, robot_radius: float = 0.0) -> bool:
        if not self.in_bounds(point, robot_radius):
            return False
        return all(not obs.contains(point, robot_radius) for obs in self.obstacles)

    def collides(self, point: Vec2, robot_radius: float = 0.0) -> bool:
        return not self.is_free(point, robot_radius)

    def clearance(self, point: Vec2) -> float:
        """Minimum distance to any obstacle surface or wall."""
        wall = min(point.x, point.y, self.width - point.x, self.height - point.y)
        if not self.obstacles:
            return wall
        return min(wall, min(obs.clearance(point) for obs in self.obstacles))

    def nearest_obstacle(self, point: Vec2) -> Obstacle | None:
        if not self.obstacles:
            return None
        return min(self.obstacles, key=lambda o: o.clearance(point))

    def add_obstacle(self, obstacle: Obstacle) -> None:
        self.obstacles.append(obstacle)

    def remove_obstacles(self, label: str) -> int:
        before = len(self.obstacles)
        self.obstacles = [o for o in self.obstacles if o.label != label]
        return before - len(self.obstacles)

    def occupancy_grid(self, resolution: float = 0.5,
                       robot_radius: float = 0.25) -> list[list[bool]]:
        """grid[row][col] is True when blocked. Row 0 is y=0."""
        cols = max(1, int(self.width / resolution))
        rows = max(1, int(self.height / resolution))
        grid: list[list[bool]] = []
        for r in range(rows):
            row = []
            for c in range(cols):
                centre = Vec2((c + 0.5) * resolution, (r + 0.5) * resolution)
                row.append(not self.is_free(centre, robot_radius))
            grid.append(row)
        # Start/goal cells are always traversable for planning.
        for pose in (self.start, self.goal):
            c = min(cols - 1, max(0, int(pose.x / resolution)))
            r = min(rows - 1, max(0, int(pose.y / resolution)))
            grid[r][c] = False
        return grid

    def cell_to_world(self, col: int, row: int, resolution: float) -> Vec2:
        return Vec2((col + 0.5) * resolution, (row + 0.5) * resolution)

    def world_to_cell(self, point: Vec2, resolution: float) -> tuple[int, int]:
        return (int(point.x / resolution), int(point.y / resolution))

    def obstacle_density(self) -> float:
        area = sum(3.141592653589793 * o.radius ** 2 if o.kind == "circle"
                   else (2 * o.radius) ** 2 for o in self.obstacles)
        return area / (self.width * self.height) if self.width and self.height else 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name, "width": self.width, "height": self.height,
            "description": self.description,
            "start": self.start.to_dict(), "goal": self.goal.to_dict(),
            "obstacles": [o.to_dict() for o in self.obstacles],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "World":
        return cls(
            name=str(data.get("name", "world")),
            width=float(data.get("width", 20.0)),
            height=float(data.get("height", 20.0)),
            description=str(data.get("description", "")),
            start=Pose.from_dict(data.get("start", {"x": 1, "y": 1})),
            goal=Pose.from_dict(data.get("goal", {"x": 18, "y": 18})),
            obstacles=[Obstacle.from_dict(o) for o in data.get("obstacles", [])],
        )
