"""Deterministic simulation engine tying planning, control and physics."""
from __future__ import annotations

import random
from dataclasses import dataclass, field
from typing import Any

from . import physics
from .controllers import GoToGoal, PurePursuit, avoidance_command
from .environment import World
from .models import RobotSpec, RobotState, SimConfig
from .pathfinding import plan_path
from .planning import shortcut_path
from .sensors import Imu, camera_detections, lidar_scan
from .telemetry import TelemetryFrame, TelemetryRecorder


@dataclass
class SimEvent:
    step: int
    kind: str
    message: str

    def to_dict(self) -> dict[str, Any]:
        return dict(vars(self))


@dataclass
class SimulationResult:
    world_name: str
    reached_goal: bool
    steps_run: int
    final_state: RobotState
    goal_distance: float
    path_length: float
    planned_waypoints: list
    telemetry: TelemetryRecorder
    events: list[SimEvent] = field(default_factory=list)
    config: SimConfig = field(default_factory=SimConfig)
    spec: RobotSpec = field(default_factory=RobotSpec)

    def summary(self) -> dict[str, Any]:
        tele = self.telemetry.summary()
        return {
            "world": self.world_name,
            "reached_goal": self.reached_goal,
            "steps_run": self.steps_run,
            "simulated_time": round(self.steps_run * self.config.dt, 3),
            "goal_distance": round(self.goal_distance, 4),
            "distance_travelled": round(self.final_state.distance_travelled, 4),
            "planned_path_length": round(self.path_length, 4),
            "collisions": self.final_state.collisions,
            "battery_remaining": round(self.final_state.battery, 3),
            "final_pose": self.final_state.pose.to_dict(),
            "telemetry": tele,
            "events": [e.to_dict() for e in self.events],
        }

    def to_dict(self) -> dict[str, Any]:
        return {
            "summary": self.summary(),
            "config": self.config.to_dict(),
            "spec": self.spec.to_dict(),
            "planned_waypoints": [w.to_dict() for w in self.planned_waypoints],
            "telemetry": self.telemetry.to_dicts(),
        }


class Simulation:
    def __init__(self, world: World, spec: RobotSpec | None = None,
                 config: SimConfig | None = None):
        self.world = world
        self.spec = spec or RobotSpec()
        self.config = config or SimConfig()
        self.state = RobotState(pose=world.start, battery=self.spec.battery_capacity)
        self.telemetry = TelemetryRecorder()
        self.events: list[SimEvent] = []
        self._rng = random.Random(self.config.seed)
        self._imu = Imu(seed=self.config.seed)
        self._step = 0
        self.planned = plan_path(world, self.config.planner,
                                 robot_radius=self.spec.radius)
        if self.planned.found:
            pts = shortcut_path(list(self.planned.waypoints), world, self.spec.radius)
            # Ensure exact goal is the final tracking target.
            if not pts or pts[-1].distance_to(world.goal.position) > 1e-9:
                pts.append(world.goal.position)
            self.tracking_path = pts
        else:
            self.tracking_path = [world.goal.position]
            self.events.append(SimEvent(0, "plan_failed",
                                        f"{self.config.planner} found no path"))
        if self.config.controller == "pure_pursuit":
            self._controller = PurePursuit(self.spec)
        elif self.config.controller == "go_to_goal":
            self._controller = GoToGoal(self.spec)
        else:
            raise ValueError(f"unknown controller {self.config.controller!r}")

    @property
    def goal_distance(self) -> float:
        return self.state.pose.distance_to(self.world.goal)

    @property
    def done(self) -> bool:
        return (self.goal_distance <= self.config.goal_tolerance
                or self._step >= self.config.max_steps
                or self.state.battery <= 0)

    def step_once(self) -> TelemetryFrame:
        cfg = self.config
        if cfg.controller == "pure_pursuit":
            command = self._controller.command(self.state.pose, self.tracking_path)
        else:
            command = self._controller.command(self.state.pose, self.world.goal.position)
        scan = lidar_scan(self.world, self.state.pose, self.spec,
                          noise_std=0.0, rng=self._rng)
        command = avoidance_command(command, scan, self.spec)
        self.state, collided = physics.step(
            self.state, command, self.spec, self.world, cfg.dt,
            cfg.battery_drain_per_meter)
        self._step += 1
        self._imu.read(self.state.pose, self.state.linear_velocity,
                       self.state.angular_velocity, cfg.dt)
        if collided:
            self.events.append(SimEvent(self._step, "collision",
                                        f"collision at ({self.state.pose.x:.2f},"
                                        f" {self.state.pose.y:.2f})"))
        frame = TelemetryFrame(
            step=self._step, time=round(self._step * cfg.dt, 6),
            x=self.state.pose.x, y=self.state.pose.y, theta=self.state.pose.theta,
            linear_velocity=self.state.linear_velocity,
            angular_velocity=self.state.angular_velocity,
            battery=self.state.battery,
            clearance=self.world.clearance(self.state.pose.position),
            min_lidar=scan.min_range, collided=collided)
        self.telemetry.record(frame)
        return frame

    def run(self, steps: int | None = None) -> SimulationResult:
        limit = steps if steps is not None else self.config.max_steps
        original_max = self.config.max_steps
        # Honour an explicit step budget without mutating caller config semantics.
        ran = 0
        while ran < limit and self.goal_distance > self.config.goal_tolerance \
                and self.state.battery > 0:
            self.step_once()
            ran += 1
            if self.config.stop_on_collision and self.state.collisions:
                self.events.append(SimEvent(self._step, "stopped",
                                            "stopped on collision"))
                break
        reached = self.goal_distance <= self.config.goal_tolerance
        self.events.append(SimEvent(
            self._step, "goal_reached" if reached else "finished",
            f"goal distance {self.goal_distance:.3f} m after {ran} steps"))
        _ = original_max
        return SimulationResult(
            world_name=self.world.name, reached_goal=reached, steps_run=ran,
            final_state=self.state, goal_distance=self.goal_distance,
            path_length=self.planned.length if self.planned.found else 0.0,
            planned_waypoints=self.tracking_path, telemetry=self.telemetry,
            events=list(self.events), config=self.config, spec=self.spec)

    def snapshot(self) -> dict[str, Any]:
        scan = lidar_scan(self.world, self.state.pose, self.spec)
        return {
            "step": self._step, "state": self.state.to_dict(),
            "goal_distance": self.goal_distance,
            "lidar": scan.to_dict(),
            "detections": [vars(d) for d in
                           camera_detections(self.world, self.state.pose, self.spec)],
        }
