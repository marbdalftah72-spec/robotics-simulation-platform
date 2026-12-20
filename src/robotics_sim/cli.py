"""Command line interface: scenarios / run / plan / validate / benchmark / render."""
from __future__ import annotations

import argparse
import json
import sys

from .api import RoboticsAPI
from .reporting import comparison_table


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="robotics-sim",
        description="Robotics Simulation Platform — 2-D wheeled robot simulation")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("scenarios", help="list built-in scenarios")

    run = sub.add_parser("run", help="run a scenario simulation")
    run.add_argument("--scenario", default="warehouse")
    run.add_argument("--steps", type=int, default=600)
    run.add_argument("--controller", default="pure_pursuit",
                     choices=["pure_pursuit", "go_to_goal"])
    run.add_argument("--planner", default="astar",
                     choices=["astar", "dijkstra", "bfs"])
    run.add_argument("--seed", type=int, default=42)
    run.add_argument("--out", help="write full run JSON to this path")
    run.add_argument("--report", action="store_true", help="print Markdown report")

    plan = sub.add_parser("plan", help="plan a path in a scenario")
    plan.add_argument("--scenario", default="warehouse")
    plan.add_argument("--algorithm", default="astar",
                      choices=["astar", "dijkstra", "bfs"])

    val = sub.add_parser("validate", help="validate a scenario world")
    val.add_argument("--scenario", default="warehouse")

    bench = sub.add_parser("benchmark", help="run all scenarios and compare")
    bench.add_argument("--steps", type=int, default=600)

    rend = sub.add_parser("render", help="ASCII-render a scenario with its path")
    rend.add_argument("--scenario", default="warehouse")

    sense = sub.add_parser("sense", help="lidar/camera snapshot at the start pose")
    sense.add_argument("--scenario", default="warehouse")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    api = RoboticsAPI()
    try:
        if args.command == "scenarios":
            for info in api.list_scenarios():
                print(f"{info['name']:<12} {info['width']}x{info['height']} "
                      f"obstacles={info['obstacles']}  {info['description']}")
        elif args.command == "run":
            result = api.run_scenario(args.scenario, steps=args.steps,
                                      controller=args.controller,
                                      planner=args.planner, seed=args.seed)
            if args.out:
                api.save_run(result, args.out)
                print(f"wrote {args.out}", file=sys.stderr)
            if args.report:
                print(api.report_markdown(result))
            else:
                print(json.dumps(result["summary"], indent=2))
        elif args.command == "plan":
            api.load_scenario(args.scenario)
            data = api.plan(args.scenario, args.algorithm)
            data.pop("waypoints", None)
            print(json.dumps(data, indent=2))
        elif args.command == "validate":
            api.load_scenario(args.scenario)
            report = api.validate(args.scenario)
            print(json.dumps(report, indent=2))
            return 0 if report["valid"] else 1
        elif args.command == "benchmark":
            print(comparison_table(api.benchmark(steps=args.steps)))
        elif args.command == "render":
            api.load_scenario(args.scenario)
            print(api.render(args.scenario))
        elif args.command == "sense":
            api.load_scenario(args.scenario)
            snap = api.sense(args.scenario)
            print(json.dumps({"min_lidar": snap["lidar"]["min_range"],
                              "clearance": snap["clearance"],
                              "detections": snap["detections"]}, indent=2))
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
