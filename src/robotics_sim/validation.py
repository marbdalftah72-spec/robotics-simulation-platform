"""Validation of worlds, robot specs and simulation configs."""
from __future__ import annotations

from dataclasses import dataclass

from .environment import World
from .models import RobotSpec, SimConfig
from .pathfinding import plan_path


@dataclass(frozen=True)
class Issue:
    code: str
    severity: str  # error | warning
    message: str

    def to_dict(self) -> dict:
        return dict(vars(self))


@dataclass
class ValidationReport:
    issues: list[Issue]

    @property
    def valid(self) -> bool:
        return not any(i.severity == "error" for i in self.issues)

    @property
    def errors(self) -> list[Issue]:
        return [i for i in self.issues if i.severity == "error"]

    @property
    def warnings(self) -> list[Issue]:
        return [i for i in self.issues if i.severity == "warning"]

    def to_dict(self) -> dict:
        return {"valid": self.valid,
                "issues": [i.to_dict() for i in self.issues]}


def validate_world(world: World, spec: RobotSpec | None = None,
                   check_reachable: bool = True) -> ValidationReport:
    spec = spec or RobotSpec()
    issues: list[Issue] = []
    if world.width <= 0 or world.height <= 0:
        issues.append(Issue("W001", "error", "world dimensions must be positive"))
    if not world.name:
        issues.append(Issue("W002", "error", "world name must not be empty"))
    for label, pose in (("start", world.start), ("goal", world.goal)):
        if not world.in_bounds(pose.position, spec.radius):
            issues.append(Issue("W003", "error", f"{label} pose is out of bounds"))
        elif world.collides(pose.position, spec.radius):
            issues.append(Issue("W004", "error", f"{label} pose collides with an obstacle"))
    if world.start.distance_to(world.goal) < 1e-9:
        issues.append(Issue("W005", "warning", "start and goal coincide"))
    for obs in world.obstacles:
        if obs.radius <= 0:
            issues.append(Issue("W006", "error",
                                f"obstacle at ({obs.x},{obs.y}) has non-positive radius"))
        if obs.kind not in ("circle", "box"):
            issues.append(Issue("W007", "error", f"unknown obstacle kind {obs.kind!r}"))
        if not world.in_bounds(obs.center):
            issues.append(Issue("W008", "warning",
                                f"obstacle centre ({obs.x},{obs.y}) is outside the world"))
    if world.obstacle_density() > 0.6:
        issues.append(Issue("W009", "warning", "obstacle density exceeds 60% of world area"))
    if check_reachable and not any(i.severity == "error" for i in issues):
        if not plan_path(world, "astar", robot_radius=spec.radius).found:
            issues.append(Issue("W010", "error", "goal is not reachable from start"))
    return ValidationReport(issues)


def validate_spec(spec: RobotSpec) -> ValidationReport:
    issues = []
    checks = [
        ("S001", spec.radius > 0, "robot radius must be positive"),
        ("S002", spec.wheel_base > 0, "wheel base must be positive"),
        ("S003", spec.max_linear_speed > 0, "max linear speed must be positive"),
        ("S004", spec.max_angular_speed > 0, "max angular speed must be positive"),
        ("S005", spec.lidar_beams >= 4, "lidar needs at least 4 beams"),
        ("S006", spec.lidar_range > 0, "lidar range must be positive"),
        ("S007", 0 < spec.camera_fov <= 6.2832, "camera FOV must be in (0, 2pi]"),
        ("S008", spec.battery_capacity > 0, "battery capacity must be positive"),
    ]
    for code, ok, message in checks:
        if not ok:
            issues.append(Issue(code, "error", message))
    return ValidationReport(issues)


def validate_config(config: SimConfig) -> ValidationReport:
    issues = []
    if config.dt <= 0:
        issues.append(Issue("C001", "error", "dt must be positive"))
    if config.dt > 1.0:
        issues.append(Issue("C002", "warning", "dt above 1s gives coarse integration"))
    if config.max_steps <= 0:
        issues.append(Issue("C003", "error", "max_steps must be positive"))
    if config.goal_tolerance <= 0:
        issues.append(Issue("C004", "error", "goal_tolerance must be positive"))
    if config.controller not in ("pure_pursuit", "go_to_goal"):
        issues.append(Issue("C005", "error", f"unknown controller {config.controller!r}"))
    if config.planner not in ("astar", "dijkstra", "bfs"):
        issues.append(Issue("C006", "error", f"unknown planner {config.planner!r}"))
    return ValidationReport(issues)


def validate_all(world: World, spec: RobotSpec, config: SimConfig) -> ValidationReport:
    return ValidationReport(validate_world(world, spec).issues
                            + validate_spec(spec).issues
                            + validate_config(config).issues)
