"""End-to-end demo: benchmark all scenarios, render one, save a run."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robotics_sim import RoboticsAPI  # noqa: E402
from robotics_sim.reporting import comparison_table  # noqa: E402


def main() -> None:
    api = RoboticsAPI()
    print("Scenarios:")
    for info in api.list_scenarios():
        print(f"  {info['name']}: {info['description']}")

    print("\nBenchmark (600 steps each):")
    print(comparison_table(api.benchmark(steps=600)))

    print("\nWarehouse map with planned path:")
    api.load_scenario("warehouse")
    print(api.render("warehouse"))

    result = api.run_scenario("open_field", steps=400)
    print("\n" + api.report_markdown(result))


if __name__ == "__main__":
    main()
