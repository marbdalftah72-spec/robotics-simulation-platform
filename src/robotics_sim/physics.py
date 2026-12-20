"""Differential-drive kinematics, limits and collision response."""
from __future__ import annotations

import math

from .environment import World
from .geometry import clamp
from .models import Command, Pose, RobotSpec, RobotState, normalize_angle


def wheel_speeds(command: Command, spec: RobotSpec) -> tuple[float, float]:
    """(left, right) wheel linear speeds for a body command."""
    half = command.angular * spec.wheel_base / 2.0
    return command.linear - half, command.linear + half


def command_from_wheels(left: float, right: float, spec: RobotSpec) -> Command:
    return Command((left + right) / 2.0, (right - left) / spec.wheel_base)


def apply_acceleration_limits(state: RobotState, command: Command,
                              spec: RobotSpec, dt: float) -> Command:
    max_delta = spec.max_acceleration * dt
    linear = state.linear_velocity + clamp(
        command.linear - state.linear_velocity, -max_delta, max_delta)
    angular = state.angular_velocity + clamp(
        command.angular - state.angular_velocity, -4 * max_delta, 4 * max_delta)
    return Command(linear, angular).clamped(spec)


def integrate_pose(pose: Pose, command: Command, dt: float) -> Pose:
    """Exact arc integration for constant (v, omega) over dt."""
    v, w = command.linear, command.angular
    theta = pose.theta
    if abs(w) < 1e-9:
        return Pose(pose.x + v * dt * math.cos(theta),
                    pose.y + v * dt * math.sin(theta), normalize_angle(theta))
    radius = v / w
    new_theta = theta + w * dt
    return Pose(
        pose.x + radius * (math.sin(new_theta) - math.sin(theta)),
        pose.y - radius * (math.cos(new_theta) - math.cos(theta)),
        normalize_angle(new_theta),
    )


def step(state: RobotState, command: Command, spec: RobotSpec,
         world: World, dt: float, battery_drain_per_meter: float = 0.05
         ) -> tuple[RobotState, bool]:
    """Advance one tick. Returns (new_state, collided).

    On collision the robot stays in place, velocity zeroes, the collision
    counter increments and a small battery penalty applies.
    """
    limited = apply_acceleration_limits(state, command.clamped(spec), spec, dt)
    candidate = integrate_pose(state.pose, limited, dt)
    collided = world.collides(candidate.position, spec.radius)
    if collided:
        return RobotState(
            pose=state.pose, linear_velocity=0.0, angular_velocity=0.0,
            battery=max(0.0, state.battery - 0.1),
            distance_travelled=state.distance_travelled,
            collisions=state.collisions + 1,
        ), True
    travelled = state.pose.distance_to(candidate)
    drain = travelled * battery_drain_per_meter + abs(limited.angular) * dt * 0.01
    return RobotState(
        pose=candidate,
        linear_velocity=limited.linear,
        angular_velocity=limited.angular,
        battery=max(0.0, state.battery - drain),
        distance_travelled=state.distance_travelled + travelled,
        collisions=state.collisions,
    ), False


def stopping_distance(speed: float, spec: RobotSpec) -> float:
    if spec.max_acceleration <= 0:
        return math.inf
    return speed * speed / (2 * spec.max_acceleration)


def kinetic_energy(state: RobotState, mass: float = 10.0) -> float:
    return 0.5 * mass * state.linear_velocity ** 2
