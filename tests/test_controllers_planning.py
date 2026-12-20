import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics_sim.controllers import PID, GoToGoal, PurePursuit, avoidance_command
from robotics_sim.environment import World
from robotics_sim.models import Command, Obstacle, Pose, RobotSpec, Vec2
from robotics_sim.planning import (build_trajectory, curvature, path_length,
                                   resample_path, shortcut_path, smooth_path,
                                   waypoints_from_path)
from robotics_sim.scenarios import get_scenario
from robotics_sim.sensors import LidarScan


class TestControllers(unittest.TestCase):
    def setUp(self):
        self.spec = RobotSpec()

    def test_pid_proportional(self):
        self.assertAlmostEqual(PID(kp=2).update(1.5, 0.1), 3.0)

    def test_pid_integral_accumulates(self):
        pid = PID(kp=0, ki=1)
        pid.update(1.0, 0.5)
        self.assertAlmostEqual(pid.update(1.0, 0.5), 1.0)

    def test_pid_output_limit_and_reset(self):
        pid = PID(kp=10, output_limit=1.0)
        self.assertEqual(pid.update(5, 0.1), 1.0)
        pid.reset()
        self.assertEqual(pid.update(0, 0.1), 0.0)

    def test_pid_rejects_bad_dt(self):
        with self.assertRaises(ValueError):
            PID().update(1.0, 0.0)

    def test_go_to_goal_forward(self):
        cmd = GoToGoal(self.spec).command(Pose(0, 0, 0), Vec2(5, 0))
        self.assertGreater(cmd.linear, 0)
        self.assertAlmostEqual(cmd.angular, 0.0)

    def test_go_to_goal_turns_toward_target(self):
        cmd = GoToGoal(self.spec).command(Pose(0, 0, 0), Vec2(0, 5))
        self.assertGreater(cmd.angular, 0)
        self.assertLess(cmd.linear, 0.1)

    def test_go_to_goal_behind_stops_linear(self):
        cmd = GoToGoal(self.spec).command(Pose(0, 0, 0), Vec2(-5, 0))
        self.assertAlmostEqual(cmd.linear, 0.0)

    def test_pure_pursuit_straight_path(self):
        path = [Vec2(0, 0), Vec2(5, 0), Vec2(10, 0)]
        cmd = PurePursuit(self.spec).command(Pose(0, 0, 0), path)
        self.assertGreater(cmd.linear, 0)
        self.assertAlmostEqual(cmd.angular, 0.0)

    def test_pure_pursuit_empty_path(self):
        self.assertEqual(PurePursuit(self.spec).command(Pose(), []), Command(0, 0))

    def test_pure_pursuit_slows_near_goal(self):
        path = [Vec2(0, 0), Vec2(0.5, 0)]
        cmd = PurePursuit(self.spec).command(Pose(0, 0, 0), path)
        self.assertLess(cmd.linear, self.spec.max_linear_speed)

    def test_avoidance_ignores_far_obstacle(self):
        scan = LidarScan((5.0,), (0.0,), 6.0)
        cmd = avoidance_command(Command(1, 0), scan, self.spec)
        self.assertEqual(cmd, Command(1, 0))

    def test_avoidance_slows_and_turns(self):
        scan = LidarScan((0.3, 5.0), (0.2, 1.0), 6.0)
        cmd = avoidance_command(Command(1, 0), scan, self.spec)
        self.assertLess(cmd.linear, 1.0)
        self.assertLess(cmd.angular, 0)  # obstacle left -> turn right

    def test_avoidance_ignores_obstacle_behind(self):
        scan = LidarScan((0.3,), (3.1,), 6.0)
        self.assertEqual(avoidance_command(Command(1, 0), scan, self.spec),
                         Command(1, 0))


class TestPlanning(unittest.TestCase):
    def test_path_length(self):
        self.assertAlmostEqual(path_length([Vec2(0, 0), Vec2(3, 4)]), 5.0)

    def test_smooth_preserves_endpoints_and_grows(self):
        pts = [Vec2(0, 0), Vec2(1, 1), Vec2(2, 0)]
        smoothed = smooth_path(pts, iterations=1)
        self.assertEqual(smoothed[0], pts[0])
        self.assertEqual(smoothed[-1], pts[-1])
        self.assertGreater(len(smoothed), len(pts))

    def test_shortcut_open_world_is_direct(self):
        world = World("t", 20, 20, [], Pose(1, 1), Pose(19, 19))
        pts = [Vec2(1, 1), Vec2(5, 9), Vec2(10, 10), Vec2(19, 19)]
        self.assertEqual(shortcut_path(pts, world), [Vec2(1, 1), Vec2(19, 19)])

    def test_shortcut_respects_obstacle(self):
        world = get_scenario("warehouse")
        from robotics_sim.pathfinding import astar
        planned = astar(world)
        short = shortcut_path(list(planned.waypoints), world)
        self.assertLess(len(short), len(planned.waypoints))
        self.assertLessEqual(path_length(short), planned.length + 1e-6)

    def test_resample_spacing(self):
        pts = resample_path([Vec2(0, 0), Vec2(10, 0)], spacing=2.0)
        self.assertEqual(pts[0], Vec2(0, 0))
        self.assertEqual(pts[-1], Vec2(10, 0))
        self.assertGreaterEqual(len(pts), 5)

    def test_resample_rejects_bad_spacing(self):
        with self.assertRaises(ValueError):
            resample_path([Vec2(0, 0), Vec2(1, 1)], spacing=0)

    def test_trajectory_speed_profile(self):
        traj = build_trajectory([Vec2(i, 0) for i in range(21)],
                                max_speed=1.0, acceleration=0.8)
        self.assertEqual(traj[0].speed, 0.0)
        self.assertEqual(traj[-1].speed, 0.0)
        self.assertLessEqual(max(p.speed for p in traj), 1.0)
        self.assertGreater(traj[-1].time, 15)

    def test_waypoints_and_curvature(self):
        pts = [Vec2(0, 0), Vec2(1, 1), Vec2(2, 0)]
        self.assertEqual(len(waypoints_from_path(pts)), 3)
        self.assertGreater(curvature(pts)[0], 0)
        straight = [Vec2(0, 0), Vec2(1, 0), Vec2(2, 0)]
        self.assertAlmostEqual(curvature(straight)[0], 0.0)


if __name__ == "__main__":
    unittest.main()
