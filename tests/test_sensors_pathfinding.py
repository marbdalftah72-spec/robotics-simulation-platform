import math
import random
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics_sim.environment import World
from robotics_sim.models import Obstacle, Pose, RobotSpec, Vec2
from robotics_sim.pathfinding import astar, bfs, dijkstra, plan_path
from robotics_sim.scenarios import get_scenario
from robotics_sim.sensors import Imu, camera_detections, cast_ray, lidar_scan


class TestSensors(unittest.TestCase):
    def setUp(self):
        self.spec = RobotSpec()
        self.world = World("t", 20, 20, [Obstacle(8, 5, 1.0, label="pillar")],
                           Pose(5, 5, 0), Pose(18, 5, 0))

    def test_cast_ray_hits_obstacle(self):
        self.assertAlmostEqual(cast_ray(self.world, Vec2(5, 5), 0.0, 10), 2.0)

    def test_cast_ray_hits_wall(self):
        self.assertAlmostEqual(cast_ray(self.world, Vec2(5, 5), math.pi, 10), 5.0)

    def test_cast_ray_max_range(self):
        empty = World("e", 100, 100, [])
        self.assertEqual(cast_ray(empty, Vec2(50, 50), 0.0, 6.0), 6.0)

    def test_lidar_scan_shape_and_min(self):
        scan = lidar_scan(self.world, Pose(5, 5, 0), self.spec)
        self.assertEqual(len(scan.ranges), self.spec.lidar_beams)
        self.assertAlmostEqual(scan.min_range, 2.0, places=5)
        self.assertTrue(scan.obstacle_ahead(threshold=2.5))
        self.assertFalse(scan.obstacle_ahead(threshold=1.0))

    def test_lidar_noise_is_seeded(self):
        a = lidar_scan(self.world, Pose(5, 5, 0), self.spec, 0.05, random.Random(7))
        b = lidar_scan(self.world, Pose(5, 5, 0), self.spec, 0.05, random.Random(7))
        self.assertEqual(a.ranges, b.ranges)

    def test_camera_sees_ahead_not_behind(self):
        ahead = camera_detections(self.world, Pose(5, 5, 0), self.spec)
        labels = [d.label for d in ahead]
        self.assertIn("pillar", labels)
        behind = camera_detections(self.world, Pose(5, 5, math.pi), self.spec)
        self.assertNotIn("pillar", [d.label for d in behind])

    def test_camera_detects_goal(self):
        world = World("t", 20, 20, [], Pose(5, 5, 0), Pose(10, 5, 0))
        labels = [d.label for d in camera_detections(world, Pose(5, 5, 0), self.spec)]
        self.assertIn("goal", labels)

    def test_imu_reading(self):
        imu = Imu(seed=1, noise_std=0.0)
        imu.read(Pose(0, 0, 0.2), 0.0, 0.5, 0.1)
        reading = imu.read(Pose(0, 0, 0.25), 0.5, 0.5, 0.1)
        self.assertAlmostEqual(reading.yaw, 0.25)
        self.assertAlmostEqual(reading.linear_acceleration, 5.0)


class TestPathfinding(unittest.TestCase):
    def test_astar_open_world(self):
        world = World("t", 10, 10, [], Pose(1, 1), Pose(9, 9))
        result = astar(world)
        self.assertTrue(result.found)
        self.assertGreater(result.length, 10)
        self.assertLess(result.length, 14)

    def test_all_algorithms_find_warehouse_path(self):
        world = get_scenario("warehouse")
        for algo in (astar, dijkstra, bfs):
            self.assertTrue(algo(world).found, algo.__name__)

    def test_astar_explores_no_more_than_dijkstra(self):
        world = get_scenario("maze")
        self.assertLessEqual(astar(world).explored, dijkstra(world).explored)

    def test_astar_cost_matches_dijkstra(self):
        world = get_scenario("corridor")
        self.assertAlmostEqual(astar(world).cost, dijkstra(world).cost, places=6)

    def test_blocked_goal_not_found(self):
        obstacles = [Obstacle(9, 5, 2.5, "box"), Obstacle(5, 5, 0.5)]
        world = World("t", 10, 10, obstacles, Pose(1, 5), Pose(9, 5))
        # Goal cell is forced free but ringed by the inflated box.
        self.assertFalse(astar(world).found)

    def test_plan_path_unknown_algorithm(self):
        with self.assertRaises(ValueError):
            plan_path(get_scenario("dock"), "greedy")

    def test_path_result_dict(self):
        data = astar(get_scenario("open_field")).to_dict()
        self.assertTrue(data["found"])
        self.assertEqual(data["algorithm"], "astar")
        self.assertTrue(data["waypoints"])


if __name__ == "__main__":
    unittest.main()
