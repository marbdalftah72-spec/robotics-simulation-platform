import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics_sim.geometry import (angle_difference, interpolate_pose,
                                   inverse_transform_point, point_in_polygon,
                                   point_segment_distance, polygon_area,
                                   ray_box_distance, ray_circle_distance,
                                   segments_intersect, transform_point)
from robotics_sim.models import (Command, Obstacle, Pose, RobotSpec, Vec2,
                                 normalize_angle)


class TestModels(unittest.TestCase):
    def test_vec_arithmetic(self):
        self.assertEqual(Vec2(1, 2) + Vec2(3, 4), Vec2(4, 6))
        self.assertEqual(Vec2(3, 4) - Vec2(1, 1), Vec2(2, 3))
        self.assertEqual(Vec2(1, 2) * 3, Vec2(3, 6))

    def test_vec_length_and_distance(self):
        self.assertAlmostEqual(Vec2(3, 4).length(), 5.0)
        self.assertAlmostEqual(Vec2(0, 0).distance_to(Vec2(3, 4)), 5.0)

    def test_vec_normalized_zero(self):
        self.assertEqual(Vec2(0, 0).normalized(), Vec2(0, 0))
        self.assertAlmostEqual(Vec2(3, 4).normalized().length(), 1.0)

    def test_vec_dot_cross(self):
        self.assertEqual(Vec2(1, 0).dot(Vec2(0, 1)), 0)
        self.assertEqual(Vec2(1, 0).cross(Vec2(0, 1)), 1)

    def test_vec_round_trip(self):
        self.assertEqual(Vec2.from_dict(Vec2(1.5, -2).to_dict()), Vec2(1.5, -2))

    def test_normalize_angle(self):
        self.assertAlmostEqual(normalize_angle(3 * math.pi), math.pi)
        self.assertAlmostEqual(normalize_angle(-math.pi), math.pi)
        self.assertAlmostEqual(normalize_angle(0.5), 0.5)

    def test_pose_heading_error(self):
        self.assertAlmostEqual(Pose(0, 0, 0).heading_error_to(Vec2(0, 1)), math.pi / 2)
        self.assertAlmostEqual(Pose(0, 0, math.pi).heading_error_to(Vec2(1, 0)), math.pi)

    def test_pose_round_trip(self):
        self.assertEqual(Pose.from_dict(Pose(1, 2, 0.3).to_dict()), Pose(1, 2, 0.3))

    def test_command_clamped(self):
        cmd = Command(5, -9).clamped(RobotSpec())
        self.assertEqual(cmd.linear, 1.0)
        self.assertEqual(cmd.angular, -2.0)

    def test_obstacle_circle_contains_and_clearance(self):
        obs = Obstacle(5, 5, 1.0)
        self.assertTrue(obs.contains(Vec2(5.5, 5)))
        self.assertFalse(obs.contains(Vec2(7, 5)))
        self.assertAlmostEqual(obs.clearance(Vec2(8, 5)), 2.0)

    def test_obstacle_box_contains_and_clearance(self):
        obs = Obstacle(5, 5, 1.0, "box")
        self.assertTrue(obs.contains(Vec2(5.9, 5.9)))
        self.assertFalse(obs.contains(Vec2(6.1, 5)))
        self.assertAlmostEqual(obs.clearance(Vec2(8, 5)), 2.0)
        self.assertLess(obs.clearance(Vec2(5, 5)), 0)

    def test_spec_round_trip_ignores_unknown(self):
        data = RobotSpec(name="x").to_dict()
        data["bogus"] = 1
        self.assertEqual(RobotSpec.from_dict(data).name, "x")


class TestGeometry(unittest.TestCase):
    def test_angle_difference_wraps(self):
        self.assertAlmostEqual(angle_difference(-3.0, 3.0), 2 * math.pi - 6.0)

    def test_point_segment_distance(self):
        self.assertAlmostEqual(
            point_segment_distance(Vec2(1, 1), Vec2(0, 0), Vec2(2, 0)), 1.0)
        self.assertAlmostEqual(
            point_segment_distance(Vec2(5, 0), Vec2(0, 0), Vec2(2, 0)), 3.0)

    def test_ray_circle(self):
        self.assertAlmostEqual(
            ray_circle_distance(Vec2(0, 0), Vec2(1, 0), Vec2(5, 0), 1.0), 4.0)
        self.assertIsNone(ray_circle_distance(Vec2(0, 0), Vec2(1, 0), Vec2(5, 5), 1.0))
        self.assertIsNone(ray_circle_distance(Vec2(0, 0), Vec2(-1, 0), Vec2(5, 0), 1.0))

    def test_ray_box(self):
        self.assertAlmostEqual(
            ray_box_distance(Vec2(0, 0), Vec2(1, 0), Vec2(5, 0), 1.0), 4.0)
        self.assertIsNone(ray_box_distance(Vec2(0, 0), Vec2(0, 1), Vec2(5, 0), 1.0))

    def test_segments_intersect(self):
        self.assertTrue(segments_intersect(Vec2(0, 0), Vec2(2, 2), Vec2(0, 2), Vec2(2, 0)))
        self.assertFalse(segments_intersect(Vec2(0, 0), Vec2(1, 0), Vec2(0, 1), Vec2(1, 1)))

    def test_polygon_area_and_contains(self):
        square = [Vec2(0, 0), Vec2(2, 0), Vec2(2, 2), Vec2(0, 2)]
        self.assertAlmostEqual(abs(polygon_area(square)), 4.0)
        self.assertTrue(point_in_polygon(Vec2(1, 1), square))
        self.assertFalse(point_in_polygon(Vec2(3, 1), square))

    def test_transform_round_trip(self):
        pose = Pose(3, 4, 0.7)
        world = transform_point(pose, Vec2(1, 0.5))
        back = inverse_transform_point(pose, world)
        self.assertAlmostEqual(back.x, 1.0)
        self.assertAlmostEqual(back.y, 0.5)

    def test_interpolate_pose_midpoint(self):
        mid = interpolate_pose(Pose(0, 0, 0), Pose(2, 4, math.pi / 2), 0.5)
        self.assertEqual((mid.x, mid.y), (1.0, 2.0))
        self.assertAlmostEqual(mid.theta, math.pi / 4)


if __name__ == "__main__":
    unittest.main()
