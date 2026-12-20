import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics_sim import RoboticsAPI
from robotics_sim.cli import main as cli_main
from robotics_sim.persistence import RunStore, load_world, save_world
from robotics_sim.reporting import (comparison_table, markdown_report,
                                    render_ascii, telemetry_csv)
from robotics_sim.scenarios import get_scenario


class TestPersistenceReporting(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.api = RoboticsAPI()
        cls.result = cls.api.run_scenario("open_field", steps=400)

    def test_save_and_load_run_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "run.json"
            self.api.save_run(self.result, path)
            loaded = self.api.load_run(path)
            self.assertEqual(loaded["summary"]["world"], "open_field")
            self.assertTrue(loaded["summary"]["reached_goal"])

    def test_world_json_round_trip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "world.json"
            save_world(get_scenario("maze"), path)
            world = load_world(path)
            self.assertEqual(world.name, "maze")
            self.assertEqual(len(world.obstacles), 13)
            data = self.api.load_world_file(path)
            self.assertEqual(data["name"], "maze")

    def test_run_store(self):
        with tempfile.TemporaryDirectory() as tmp:
            with RunStore(Path(tmp) / "runs.db") as store:
                run_id = store.add_run(self.result)
                self.assertEqual(store.count(), 1)
                rows = store.list_runs("open_field")
                self.assertEqual(rows[0]["id"], run_id)
                self.assertEqual(store.get_run(run_id)["summary"]["world"],
                                 "open_field")
                self.assertIsNotNone(store.best_run("open_field"))
                self.assertIsNone(store.best_run("warehouse"))
                self.assertIsNone(store.get_run(9999))

    def test_markdown_report(self):
        text = markdown_report(self.result)
        self.assertIn("# Simulation report: open_field", text)
        self.assertIn("Reached goal: **yes**", text)
        self.assertIn("## Events", text)

    def test_telemetry_csv(self):
        text = telemetry_csv(self.result)
        lines = text.strip().splitlines()
        self.assertIn("step,time,x,y", lines[0])
        self.assertEqual(len(lines) - 1, self.result["summary"]["steps_run"])
        self.assertEqual(telemetry_csv({"telemetry": []}), "")

    def test_comparison_table(self):
        table = comparison_table([self.result["summary"]])
        self.assertIn("| open_field | yes |", table)

    def test_render_ascii(self):
        art = render_ascii(get_scenario("dock"))
        self.assertIn("S", art)
        self.assertIn("G", art)
        self.assertIn("#", art)


class TestCLI(unittest.TestCase):
    def run_cli(self, argv):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = cli_main(argv)
        return code, out.getvalue(), err.getvalue()

    def test_scenarios_command(self):
        code, out, _ = self.run_cli(["scenarios"])
        self.assertEqual(code, 0)
        self.assertIn("warehouse", out)
        self.assertIn("open_field", out)

    def test_run_command_json(self):
        code, out, _ = self.run_cli(
            ["run", "--scenario", "open_field", "--steps", "400"])
        self.assertEqual(code, 0)
        summary = json.loads(out)
        self.assertTrue(summary["reached_goal"])

    def test_run_command_report_and_outfile(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = str(Path(tmp) / "r.json")
            code, out, _ = self.run_cli(
                ["run", "--scenario", "dock", "--steps", "50",
                 "--report", "--out", path])
            self.assertEqual(code, 0)
            self.assertIn("# Simulation report: dock", out)
            self.assertTrue(Path(path).exists())

    def test_plan_command(self):
        code, out, _ = self.run_cli(["plan", "--scenario", "corridor"])
        self.assertEqual(code, 0)
        self.assertTrue(json.loads(out)["found"])

    def test_validate_command(self):
        code, out, _ = self.run_cli(["validate", "--scenario", "maze"])
        self.assertEqual(code, 0)
        self.assertTrue(json.loads(out)["valid"])

    def test_render_and_sense_commands(self):
        code, out, _ = self.run_cli(["render", "--scenario", "warehouse"])
        self.assertEqual(code, 0)
        self.assertIn("#", out)
        code, out, _ = self.run_cli(["sense", "--scenario", "open_field"])
        self.assertEqual(code, 0)
        self.assertIn("min_lidar", json.loads(out))

    def test_unknown_scenario_exit_code(self):
        code, _, err = self.run_cli(["run", "--scenario", "moon"])
        self.assertEqual(code, 2)
        self.assertIn("error", err)


if __name__ == "__main__":
    unittest.main()
