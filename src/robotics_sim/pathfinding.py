"""Grid pathfinding: A*, Dijkstra and BFS with 8-connectivity."""
from __future__ import annotations

import heapq
import math
from collections import deque
from dataclasses import dataclass

from .environment import World
from .models import Vec2

Cell = tuple[int, int]  # (col, row)
_DIRS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
         (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


@dataclass(frozen=True)
class PathResult:
    found: bool
    cells: tuple[Cell, ...]
    waypoints: tuple[Vec2, ...]
    cost: float
    explored: int
    algorithm: str

    @property
    def length(self) -> float:
        total = 0.0
        for a, b in zip(self.waypoints, self.waypoints[1:]):
            total += a.distance_to(b)
        return total

    def to_dict(self) -> dict:
        return {"found": self.found, "algorithm": self.algorithm,
                "cost": self.cost, "explored": self.explored,
                "length": self.length,
                "waypoints": [w.to_dict() for w in self.waypoints]}


def _neighbours(grid, cell):
    rows, cols = len(grid), len(grid[0]) if grid else 0
    c, r = cell
    for dc, dr, cost in _DIRS:
        nc, nr = c + dc, r + dr
        if not (0 <= nc < cols and 0 <= nr < rows) or grid[nr][nc]:
            continue
        # Prevent cutting corners through blocked orthogonal neighbours.
        if dc and dr and (grid[r][nc] or grid[nr][c]):
            continue
        yield (nc, nr), cost


def _reconstruct(came_from, goal, world, resolution, cost, explored, algo):
    cells = [goal]
    while cells[-1] in came_from:
        cells.append(came_from[cells[-1]])
    cells.reverse()
    waypoints = tuple(world.cell_to_world(c, r, resolution) for c, r in cells)
    return PathResult(True, tuple(cells), waypoints, cost, explored, algo)


def _search(world, resolution, robot_radius, algo):
    grid = world.occupancy_grid(resolution, robot_radius)
    rows, cols = len(grid), len(grid[0])
    clamp_cell = lambda p: (min(cols - 1, max(0, int(p.x / resolution))),
                            min(rows - 1, max(0, int(p.y / resolution))))
    start, goal = clamp_cell(world.start.position), clamp_cell(world.goal.position)
    if start == goal:
        wp = (world.start.position, world.goal.position)
        return PathResult(True, (start,), wp, 0.0, 1, algo)

    def heuristic(cell):
        return math.hypot(cell[0] - goal[0], cell[1] - goal[1])

    came_from: dict[Cell, Cell] = {}
    g_score = {start: 0.0}
    explored = 0
    if algo == "bfs":
        frontier = deque([start])
        seen = {start}
        while frontier:
            cell = frontier.popleft()
            explored += 1
            if cell == goal:
                return _reconstruct(came_from, goal, world, resolution,
                                    g_score[cell] * resolution, explored, algo)
            for nxt, cost in _neighbours(grid, cell):
                if nxt not in seen:
                    seen.add(nxt)
                    came_from[nxt] = cell
                    g_score[nxt] = g_score[cell] + cost
                    frontier.append(nxt)
        return PathResult(False, (), (), math.inf, explored, algo)

    heap = [(heuristic(start) if algo == "astar" else 0.0, 0.0, start)]
    closed = set()
    while heap:
        _, g, cell = heapq.heappop(heap)
        if cell in closed:
            continue
        closed.add(cell)
        explored += 1
        if cell == goal:
            return _reconstruct(came_from, goal, world, resolution,
                                g * resolution, explored, algo)
        for nxt, cost in _neighbours(grid, cell):
            ng = g + cost
            if ng < g_score.get(nxt, math.inf):
                g_score[nxt] = ng
                came_from[nxt] = cell
                priority = ng + (heuristic(nxt) if algo == "astar" else 0.0)
                heapq.heappush(heap, (priority, ng, nxt))
    return PathResult(False, (), (), math.inf, explored, algo)


def astar(world: World, resolution: float = 0.5, robot_radius: float = 0.25) -> PathResult:
    return _search(world, resolution, robot_radius, "astar")


def dijkstra(world: World, resolution: float = 0.5, robot_radius: float = 0.25) -> PathResult:
    return _search(world, resolution, robot_radius, "dijkstra")


def bfs(world: World, resolution: float = 0.5, robot_radius: float = 0.25) -> PathResult:
    return _search(world, resolution, robot_radius, "bfs")


ALGORITHMS = {"astar": astar, "dijkstra": dijkstra, "bfs": bfs}


def plan_path(world: World, algorithm: str = "astar", resolution: float = 0.5,
              robot_radius: float = 0.25) -> PathResult:
    if algorithm not in ALGORITHMS:
        raise ValueError(f"unknown algorithm {algorithm!r}; choose from {sorted(ALGORITHMS)}")
    return ALGORITHMS[algorithm](world, resolution, robot_radius)
