import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics_sim import RoboticsAPI
from robotics_sim.models import Obstacle, Pose, RobotSpec, SimConfig
from robotics_sim.scenarios import get_scenario, list_scenarios
from robotics_sim.simulation import Simulation
from robotics_sim.validation import (validate_all, validate_config,
                                     validate_spec, validate_world)


class TestSimulation(unittest.TestCase):
    def test_open_field_reaches_goal(self):
        result = Simulation(get_scenario("open_field")).run(400)
        self.assertTrue(result.reached_goal)
        self.assertEqual(result.final_state.collisions, 0)
        self.assertLess(result.steps_run, 400)

    def test_warehouse_reaches_goal(self):
        result = Simulation(get_scenario("warehouse")).run(600)
        self.assertTrue(result.reached_goal)

    def test_step_budget_respected(self):
        result = Simulation(get_scenario("maze")).run(10)
        self.assertEqual(result.steps_run, 10)
        self.assertFalse(result.reached_goal)
        self.assertEqual(len(result.telemetry), 10)

    def test_deterministic_same_seed(self):
        a = Simulation(get_scenario("corridor"),
                       config=SimConfig(seed=3)).run(300).summary()
        b = Simulation(get_scenario("corridor"),
                       config=SimConfig(seed=3)).run(300).summary()
        self.assertEqual(a["final_pose"], b["final_pose"])
        self.assertEqual(a["distance_travelled"], b["distance_travelled"])

    def test_summary_and_dict_shape(self):
        result = Simulation(get_scenario("dock")).run(50)
        summary = result.summary()
        for key in ("world", "reached_goal", "steps_run", "collisions",
                    "battery_remaining", "telemetry", "events"):
            self.assertIn(key, summary)
        data = result.to_dict()
        self.assertIn("planned_waypoints", data)
        self.assertEqual(len(data["telemetry"]), 50)

    def test_snapshot(self):
        sim = Simulation(get_scenario("open_field"))
        sim.step_once()
        snap = sim.snapshot()
        self.assertEqual(snap["step"], 1)
        self.assertIn("lidar", snap)
        self.assertIn("detections", snap)

    def test_unknown_controller_rejected(self):
        with self.assertRaises(ValueError):
            Simulation(get_scenario("dock"), config=SimConfig(controller="magic"))

    def test_go_to_goal_controller_moves(self):
        sim = Simulation(get_scenario("open_field"),
                         config=SimConfig(controller="go_to_goal"))
        result = sim.run(400)
        self.assertGreater(result.final_state.distance_travelled, 5)


class TestScenariosValidation(unittest.TestCase):
    def test_five_scenarios_listed(self):
        names = [s["name"] for s in list_scenarios()]
        self.assertEqual(names, ["warehouse", "corridor", "maze",
                                 "open_field", "dock"])

    def test_unknown_scenario(self):
        with self.assertRaises(ValueError):
            get_scenario("moon")

    def test_all_scenarios_valid(self):
        for info in list_scenarios():
            report = validate_world(get_scenario(info["name"]))
            self.assertTrue(report.valid, (info["name"], report.to_dict()))

    def test_validation_catches_colliding_start(self):
        world = get_scenario("open_field")
        world.start = Pose(6, 6, 0)  # inside the tree obstacle
        report = validate_world(world)
        self.assertFalse(report.valid)
        self.assertIn("W004", [i.code for i in report.errors])

    def test_validation_catches_bad_obstacle(self):
        world = get_scenario("open_field")
        world.obstacles.append(Obstacle(3, 3, -1, "hexagon"))
        codes = [i.code for i in validate_world(world, check_reachable=False).errors]
        self.assertIn("W006", codes)
        self.assertIn("W007", codes)

    def test_validate_spec_and_config(self):
        self.assertFalse(validate_spec(RobotSpec(radius=0)).valid)
        self.assertTrue(validate_spec(RobotSpec()).valid)
        self.assertFalse(validate_config(SimConfig(dt=0)).valid)
        self.assertFalse(validate_config(SimConfig(planner="x")).valid)
        report = validate_all(get_scenario("dock"), RobotSpec(), SimConfig())
        self.assertTrue(report.valid)


class TestAPI(unittest.TestCase):
    def setUp(self):
        self.api = RoboticsAPI()

    def test_run_scenario(self):
        result = self.api.run_scenario("open_field", steps=400)
        self.assertTrue(result["summary"]["reached_goal"])

    def test_create_and_run_custom_world(self):
        self.api.create_world("lab", 20, 12,
                              obstacles=[Obstacle(5, 5, 1.0, "circle", "pillar")],
                              start=Pose(1, 1, 0), goal=Pose(18, 10, 0))
        self.assertIn("lab", self.api.list_worlds())
        self.assertTrue(self.api.validate("lab")["valid"])
        plan = self.api.plan("lab")
        self.assertTrue(plan["found"])
        self.assertIn("shortcut_waypoints", plan)
        result = self.api.run("lab", steps=600)
        self.assertTrue(result["summary"]["reached_goal"])

    def test_compare_planners_and_trajectory(self):
        self.api.load_scenario("corridor")
        compared = self.api.compare_planners("corridor")
        self.assertEqual(set(compared), {"astar", "dijkstra", "bfs"})
        self.assertTrue(all(v["found"] for v in compared.values()))
        traj = self.api.trajectory("corridor")
        self.assertGreater(len(traj), 5)
        self.assertEqual(traj[-1]["speed"], 0.0)

    def test_sense_and_render(self):
        self.api.load_scenario("warehouse")
        snap = self.api.sense("warehouse")
        self.assertIn("lidar", snap)
        art = self.api.render("warehouse")
        self.assertIn("S", art)
        self.assertIn("G", art)
        self.assertIn("#", art)

    def test_report_requires_run(self):
        with self.assertRaises(ValueError):
            RoboticsAPI().report_markdown()

    def test_unknown_world_raises(self):
        with self.assertRaises(ValueError):
            self.api.run("nowhere", steps=10)


if __name__ == "__main__":
    unittest.main()
