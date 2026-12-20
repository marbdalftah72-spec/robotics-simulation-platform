"""RoboticsAPI: a facade over every subsystem of the platform."""
from __future__ import annotations

from pathlib import Path
from typing import Any

from . import persistence, reporting, scenarios, validation
from .environment import World
from .models import Obstacle, Pose, RobotSpec, SimConfig
from .pathfinding import plan_path
from .planning import build_trajectory, resample_path, shortcut_path, smooth_path
from .sensors import camera_detections, lidar_scan
from .simulation import Simulation


class RoboticsAPI:
    """Stateful facade: register worlds, plan, run, validate, persist, report."""

    def __init__(self, spec: RobotSpec | None = None):
        self.spec = spec or RobotSpec()
        self._worlds: dict[str, World] = {}
        self._last_result: dict | None = None

    # -- worlds ---------------------------------------------------------
    def list_scenarios(self) -> list[dict]:
        return scenarios.list_scenarios()

    def create_world(self, name: str, width: float = 20.0, height: float = 20.0,
                     obstacles: list[Obstacle] | None = None,
                     start: Pose | None = None, goal: Pose | None = None,
                     description: str = "") -> dict:
        world = World(name, width, height, list(obstacles or []),
                      start or Pose(1, 1, 0), goal or Pose(width - 1, height - 1, 0),
                      description)
        self._worlds[name] = world
        return world.to_dict()

    def load_scenario(self, name: str) -> dict:
        world = scenarios.get_scenario(name)
        self._worlds[name] = world
        return world.to_dict()

    def get_world(self, name: str) -> World:
        if name not in self._worlds:
            self.load_scenario(name)  # raises ValueError for unknown names
        return self._worlds[name]

    def list_worlds(self) -> list[str]:
        return sorted(self._worlds)

    # -- planning -------------------------------------------------------
    def plan(self, name: str, algorithm: str = "astar",
             resolution: float = 0.5, shortcut: bool = True) -> dict:
        world = self.get_world(name)
        result = plan_path(world, algorithm, resolution, self.spec.radius)
        data = result.to_dict()
        if result.found and shortcut:
            pts = shortcut_path(list(result.waypoints), world, self.spec.radius)
            data["shortcut_waypoints"] = [p.to_dict() for p in pts]
            data["shortcut_length"] = round(
                sum(a.distance_to(b) for a, b in zip(pts, pts[1:])), 4)
        return data

    def trajectory(self, name: str, algorithm: str = "astar",
                   max_speed: float = 1.0) -> list[dict]:
        world = self.get_world(name)
        result = plan_path(world, algorithm, robot_radius=self.spec.radius)
        if not result.found:
            return []
        pts = resample_path(shortcut_path(list(result.waypoints), world,
                                          self.spec.radius), 0.5)
        return [vars(p) for p in build_trajectory(pts, max_speed)]

    def smooth(self, name: str, algorithm: str = "astar") -> list[dict]:
        world = self.get_world(name)
        result = plan_path(world, algorithm, robot_radius=self.spec.radius)
        if not result.found:
            return []
        return [p.to_dict() for p in smooth_path(result.waypoints)]

    # -- simulation -----------------------------------------------------
    def run(self, name: str, steps: int | None = None,
            controller: str = "pure_pursuit", planner: str = "astar",
            dt: float = 0.1, seed: int = 42) -> dict:
        world = self.get_world(name)
        config = SimConfig(dt=dt, max_steps=steps or 1000, controller=controller,
                           planner=planner, seed=seed)
        result = Simulation(world, self.spec, config).run(steps)
        self._last_result = result.to_dict()
        return self._last_result

    def run_scenario(self, name: str, steps: int | None = None, **kwargs) -> dict:
        self.load_scenario(name)
        return self.run(name, steps=steps, **kwargs)

    def benchmark(self, steps: int = 600) -> list[dict]:
        """Run every built-in scenario; return their summaries."""
        summaries = []
        for info in self.list_scenarios():
            summaries.append(self.run_scenario(info["name"], steps=steps)["summary"])
        return summaries

    def compare_planners(self, name: str) -> dict[str, dict]:
        return {algo: self.plan(name, algo) for algo in ("astar", "dijkstra", "bfs")}

    # -- sensing / validation -------------------------------------------
    def sense(self, name: str, pose: Pose | None = None) -> dict:
        world = self.get_world(name)
        pose = pose or world.start
        return {"lidar": lidar_scan(world, pose, self.spec).to_dict(),
                "detections": [vars(d) for d in
                               camera_detections(world, pose, self.spec)],
                "clearance": world.clearance(pose.position)}

    def validate(self, name: str) -> dict:
        return validation.validate_world(self.get_world(name), self.spec).to_dict()

    # -- persistence / reporting -----------------------------------------
    def save_run(self, result: dict, path: str | Path) -> str:
        return str(persistence.save_run(result, path))

    def load_run(self, path: str | Path) -> dict:
        return persistence.load_json(path)

    def save_world(self, name: str, path: str | Path) -> str:
        return str(persistence.save_world(self.get_world(name), path))

    def load_world_file(self, path: str | Path) -> dict:
        world = persistence.load_world(path)
        self._worlds[world.name] = world
        return world.to_dict()

    def report_markdown(self, result: dict | None = None) -> str:
        result = result or self._last_result
        if result is None:
            raise ValueError("no run yet; pass a result or run a scenario first")
        return reporting.markdown_report(result)

    def telemetry_csv(self, result: dict | None = None) -> str:
        result = result or self._last_result
        if result is None:
            raise ValueError("no run yet; pass a result or run a scenario first")
        return reporting.telemetry_csv(result)

    def render(self, name: str, with_path: bool = True) -> str:
        world = self.get_world(name)
        path = None
        if with_path:
            planned = plan_path(world, "astar", robot_radius=self.spec.radius)
            path = shortcut_path(list(planned.waypoints), world, self.spec.radius) \
                if planned.found else None
        return reporting.render_ascii(world, path)
