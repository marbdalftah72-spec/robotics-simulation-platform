# Usage

All commands run from the project root with `PYTHONPATH=src`.

## CLI

```bash
PYTHONPATH=src python3 -m robotics_sim scenarios
PYTHONPATH=src python3 -m robotics_sim run --scenario warehouse --steps 600
PYTHONPATH=src python3 -m robotics_sim run --scenario maze --report --out run.json
PYTHONPATH=src python3 -m robotics_sim run --scenario corridor --planner dijkstra --controller go_to_goal
PYTHONPATH=src python3 -m robotics_sim plan --scenario dock --algorithm bfs
PYTHONPATH=src python3 -m robotics_sim validate --scenario warehouse
PYTHONPATH=src python3 -m robotics_sim benchmark --steps 600
PYTHONPATH=src python3 -m robotics_sim render --scenario warehouse
PYTHONPATH=src python3 -m robotics_sim sense --scenario open_field
```

Exit codes: `0` success, `1` validation failed, `2` bad input (unknown
scenario/algorithm/controller).

## Python API

```python
from robotics_sim import RoboticsAPI, Pose, Obstacle

api = RoboticsAPI()

# Built-in scenario end to end
result = api.run_scenario("warehouse", steps=600)
assert result["summary"]["reached_goal"]
print(api.report_markdown(result))
api.save_run(result, "runs/warehouse.json")

# Custom world
api.create_world("lab", width=20, height=12,
                 obstacles=[Obstacle(5, 5, 1.0, "circle", "pillar"),
                            Obstacle(12, 8, 1.5, "box", "bench")],
                 start=Pose(1, 1, 0), goal=Pose(18, 10, 0))
print(api.validate("lab"))            # coded issues, valid flag
print(api.plan("lab", "astar"))       # cost, length, shortcut waypoints
print(api.compare_planners("lab"))    # astar vs dijkstra vs bfs
print(api.trajectory("lab"))          # timed speed profile
print(api.render("lab"))              # ASCII map with path
result = api.run("lab", steps=600)
print(api.telemetry_csv(result)[:200])
```

## Persistence

```python
from robotics_sim.persistence import RunStore

with RunStore("runs.db") as store:
    store.add_run(result)
    print(store.list_runs())
    print(store.best_run("lab"))   # fewest collisions, shortest distance
```

Worlds round-trip through JSON: `api.save_world("lab", "lab.json")` then
`api.load_world_file("lab.json")` in any later session.
