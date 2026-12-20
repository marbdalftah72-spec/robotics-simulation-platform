"""Robotics Simulation Platform — dependency-free 2-D robot simulation."""
from .api import RoboticsAPI
from .environment import World
from .models import (Command, Obstacle, Pose, RobotSpec, RobotState,
                     SimConfig, Vec2, Waypoint)
from .pathfinding import plan_path
from .scenarios import get_scenario, list_scenarios
from .simulation import Simulation, SimulationResult

__version__ = "1.0.0"
__all__ = [
    "RoboticsAPI", "World", "Command", "Obstacle", "Pose", "RobotSpec",
    "RobotState", "SimConfig", "Vec2", "Waypoint", "plan_path",
    "get_scenario", "list_scenarios", "Simulation", "SimulationResult",
    "__version__",
]
