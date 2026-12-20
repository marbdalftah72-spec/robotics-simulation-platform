import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics_sim import physics
from robotics_sim.environment import World
from robotics_sim.models import Command, Obstacle, Pose, RobotSpec, RobotState, Vec2


class TestPhysics(unittest.TestCase):
    def setUp(self):
        self.spec = RobotSpec()
        self.world = World("t", 20, 20, [], Pose(1, 1), Pose(19, 19))

    def test_straight_integration(self):
        pose = physics.integrate_pose(Pose(0, 0, 0), Command(1, 0), 2.0)
        self.assertAlmostEqual(pose.x, 2.0)
        self.assertAlmostEqual(pose.y, 0.0)

    def test_arc_integration_quarter_turn(self):
        pose = physics.integrate_pose(Pose(0, 0, 0), Command(1, 1), math.pi / 2)
        self.assertAlmostEqual(pose.x, 1.0, places=6)
        self.assertAlmostEqual(pose.y, 1.0, places=6)
        self.assertAlmostEqual(pose.theta, math.pi / 2)

    def test_pure_rotation(self):
        pose = physics.integrate_pose(Pose(3, 3, 0), Command(0, 1), 1.0)
        self.assertEqual((pose.x, pose.y), (3, 3))
        self.assertAlmostEqual(pose.theta, 1.0)

    def test_wheel_speeds_round_trip(self):
        left, right = physics.wheel_speeds(Command(0.5, 1.0), self.spec)
        cmd = physics.command_from_wheels(left, right, self.spec)
        self.assertAlmostEqual(cmd.linear, 0.5)
        self.assertAlmostEqual(cmd.angular, 1.0)

    def test_acceleration_limit(self):
        state = RobotState(pose=Pose(5, 5), linear_velocity=0.0)
        limited = physics.apply_acceleration_limits(
            state, Command(1, 0), self.spec, dt=0.1)
        self.assertAlmostEqual(limited.linear, 0.15)

    def test_step_moves_and_drains_battery(self):
        state = RobotState(pose=Pose(5, 5), linear_velocity=1.0, battery=100)
        new, collided = physics.step(state, Command(1, 0), self.spec, self.world, 0.1)
        self.assertFalse(collided)
        self.assertGreater(new.pose.x, 5)
        self.assertLess(new.battery, 100)
        self.assertGreater(new.distance_travelled, 0)

    def test_step_collision_stays_put(self):
        world = World("t", 20, 20, [Obstacle(5.6, 5, 0.5)], Pose(1, 1), Pose(19, 19))
        state = RobotState(pose=Pose(5, 5), linear_velocity=1.0)
        new, collided = physics.step(state, Command(1, 0), self.spec, world, 0.5)
        self.assertTrue(collided)
        self.assertEqual(new.pose, state.pose)
        self.assertEqual(new.collisions, 1)
        self.assertEqual(new.linear_velocity, 0)

    def test_step_wall_collision(self):
        state = RobotState(pose=Pose(19.8, 5), linear_velocity=1.0)
        _, collided = physics.step(state, Command(1, 0), self.spec, self.world, 0.5)
        self.assertTrue(collided)

    def test_stopping_distance(self):
        self.assertAlmostEqual(physics.stopping_distance(1.5, self.spec), 0.75)


class TestEnvironment(unittest.TestCase):
    def setUp(self):
        self.world = World("t", 20, 10, [Obstacle(5, 5, 1.0)],
                           Pose(1, 1), Pose(19, 9))

    def test_bounds_and_free(self):
        self.assertTrue(self.world.is_free(Vec2(2, 2)))
        self.assertFalse(self.world.is_free(Vec2(-1, 2)))
        self.assertFalse(self.world.is_free(Vec2(5, 5)))
        self.assertTrue(self.world.collides(Vec2(5.5, 5), 0.25))

    def test_clearance(self):
        self.assertAlmostEqual(self.world.clearance(Vec2(8, 5)), 2.0)
        self.assertAlmostEqual(self.world.clearance(Vec2(0.5, 5)), 0.5)

    def test_nearest_obstacle(self):
        self.assertIsNotNone(self.world.nearest_obstacle(Vec2(0, 0)))
        empty = World("e", 10, 10, [])
        self.assertIsNone(empty.nearest_obstacle(Vec2(0, 0)))

    def test_add_remove_obstacles(self):
        self.world.add_obstacle(Obstacle(9, 9, 0.5, label="tmp"))
        self.assertEqual(self.world.remove_obstacles("tmp"), 1)
        self.assertEqual(len(self.world.obstacles), 1)

    def test_occupancy_grid_shape_and_blocked(self):
        grid = self.world.occupancy_grid(0.5, 0.25)
        self.assertEqual(len(grid), 20)
        self.assertEqual(len(grid[0]), 40)
        self.assertTrue(grid[10][10])       # obstacle centre cell
        self.assertFalse(grid[2][2])        # start cell forced free

    def test_cell_world_conversion(self):
        centre = self.world.cell_to_world(2, 3, 0.5)
        self.assertEqual(self.world.world_to_cell(centre, 0.5), (2, 3))

    def test_world_round_trip(self):
        clone = World.from_dict(self.world.to_dict())
        self.assertEqual(clone.name, "t")
        self.assertEqual(len(clone.obstacles), 1)
        self.assertEqual(clone.goal, Pose(19, 9, 0))


if __name__ == "__main__":
    unittest.main()
