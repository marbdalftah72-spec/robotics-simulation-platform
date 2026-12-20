"""Built-in scenarios: warehouse, corridor, maze, open field, dock."""
from __future__ import annotations

from .environment import World
from .models import Obstacle, Pose


def warehouse() -> World:
    obstacles = []
    for row_y in (4.0, 8.0, 12.0):
        for x in (4.0, 8.0, 12.0, 16.0):
            obstacles.append(Obstacle(x, row_y, 1.0, "box", f"shelf-{x}-{row_y}"))
    return World("warehouse", 20, 16, obstacles, Pose(1, 1, 0), Pose(19, 15, 0),
                 "Shelf aisles in a fulfilment warehouse")


def corridor() -> World:
    obstacles = [Obstacle(x, 6.0, 0.6, "box", "wall-low") for x in (3, 5, 7, 9, 11, 13)]
    obstacles += [Obstacle(x, 10.0, 0.6, "box", "wall-high") for x in (5, 7, 9, 11, 13, 15)]
    return World("corridor", 18, 16, obstacles, Pose(1, 8, 0), Pose(17, 8, 0),
                 "Staggered corridor walls forcing an S-route")


def maze() -> World:
    obstacles = []
    for x, y in [(5, 3), (5, 5), (5, 7), (5, 9), (10, 7), (10, 9), (10, 11),
                 (10, 13), (15, 3), (15, 5), (15, 7), (8, 13), (13, 13)]:
        obstacles.append(Obstacle(float(x), float(y), 0.8, "box", "maze-wall"))
    return World("maze", 20, 16, obstacles, Pose(1, 1, 0), Pose(19, 15, 0),
                 "Offset wall segments forming a simple maze")


def open_field() -> World:
    obstacles = [Obstacle(6, 6, 1.0, "circle", "tree"),
                 Obstacle(12, 10, 1.2, "circle", "rock"),
                 Obstacle(9, 3, 0.7, "circle", "bush")]
    return World("open_field", 18, 14, obstacles, Pose(1, 7, 0), Pose(17, 7, 0),
                 "Sparse circular obstacles in an open field")


def dock() -> World:
    obstacles = [Obstacle(10, y, 0.9, "box", "container") for y in (3, 6, 11, 14)]
    obstacles.append(Obstacle(5, 8, 0.8, "circle", "barrel"))
    obstacles.append(Obstacle(15, 8, 0.8, "circle", "barrel"))
    return World("dock", 20, 17, obstacles, Pose(1, 8.5, 0), Pose(19, 8.5, 0),
                 "Container rows with a central gap")


SCENARIO_BUILDERS = {
    "warehouse": warehouse, "corridor": corridor, "maze": maze,
    "open_field": open_field, "dock": dock,
}


def list_scenarios() -> list[dict]:
    out = []
    for name, builder in SCENARIO_BUILDERS.items():
        w = builder()
        out.append({"name": name, "description": w.description,
                    "width": w.width, "height": w.height,
                    "obstacles": len(w.obstacles)})
    return out


def get_scenario(name: str) -> World:
    if name not in SCENARIO_BUILDERS:
        raise ValueError(f"unknown scenario {name!r}; choose from {sorted(SCENARIO_BUILDERS)}")
    return SCENARIO_BUILDERS[name]()
