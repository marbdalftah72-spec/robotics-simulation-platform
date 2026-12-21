# Robotics Simulation Platform

A dependency-free Python platform for simulating differential-drive
wheeled robots in 2-D worlds: kinematics, grid environments, lidar / camera /
IMU sensor models, A* / Dijkstra / BFS pathfinding, PID and pure-pursuit
controllers, trajectory planning and smoothing, deterministic simulation
with event logging, telemetry, validation, JSON/SQLite persistence,
Markdown/CSV reporting, built-in scenarios, a programmatic API, and a CLI.

Only the Python standard library is used (Python 3.10+).

## Quick start

```bash
cd project26-robotics-simulation-platform
PYTHONPATH=src python3 -m robotics_sim scenarios
PYTHONPATH=src python3 -m robotics_sim run --scenario warehouse --steps 300
PYTHONPATH=src python3 -m robotics_sim plan --scenario corridor
PYTHONPATH=src python3 -m robotics_sim validate --scenario maze
PYTHONPATH=src python3 examples/demo.py
PYTHONPATH=src python3 -m unittest discover -s tests -v
```

## Programmatic API

```python
from robotics_sim import RoboticsAPI

api = RoboticsAPI()
result = api.run_scenario("warehouse", steps=300)
print(result["summary"]["reached_goal"], result["summary"]["distance_travelled"])
print(api.report_markdown(result))
api.save_run(result, "run.json")
```

Custom worlds:

```python
from robotics_sim import RoboticsAPI, Pose, Obstacle

api = RoboticsAPI()
api.create_world("lab", width=20, height=12,
                 obstacles=[Obstacle(5, 5, 1.0, "circle")],
                 start=Pose(1, 1, 0), goal=Pose(18, 10, 0))
path = api.plan("lab", algorithm="astar")
result = api.run("lab", steps=500, controller="pure_pursuit")
```

## Subsystems

| Module | Responsibility |
|---|---|
| `models` | Vec2, Pose, RobotSpec, Obstacle, Waypoint, Command, SimConfig |
| `geometry` | angles, distances, segment/circle intersection, transforms |
| `physics` | differential-drive kinematics, velocity limits, collision |
| `environment` | bounded world, obstacle queries, occupancy grid |
| `sensors` | lidar ray-casting, camera FOV, IMU with seeded noise |
| `pathfinding` | A*, Dijkstra, BFS on occupancy grids |
| `controllers` | PID, go-to-goal, pure-pursuit path tracking |
| `planning` | waypoint trajectories, smoothing, speed profiles |
| `simulation` | deterministic stepping engine, events, termination |
| `telemetry` | per-step recording, aggregate statistics |
| `validation` | scenario/config/world validation with coded issues |
| `persistence` | JSON and SQLite save/load of worlds and runs |
| `reporting` | Markdown and CSV reports, ASCII world rendering |
| `scenarios` | built-in warehouse / corridor / maze / open-field worlds |
| `api` | `RoboticsAPI` facade over every subsystem |
| `cli` | argparse command line (`scenarios/run/plan/validate/report`) |

See `docs/` for architecture, usage, API reference and scenario design.

## Testing

```bash
PYTHONPATH=src python3 -m unittest discover -s tests -v
```

The suite covers geometry, physics, sensors, pathfinding, controllers,
planning, simulation, validation, persistence, reporting, scenarios,
the API facade and the CLI.

## License

MIT — see `LICENSE`.


---

## 🖼️ Project Snapshot

![Robotics Simulation Platform cover](https://capsule-render.vercel.app/api?type=waving&color=0:0f2027,50:203a43,100:2c5364&height=160&section=header&text=Robotics%20Simulation&fontSize=38&fontColor=ffffff&animation=fadeIn)

![Robotics Simulation Platform repository card](https://github-readme-stats.vercel.app/api/pin/?username=marbdalftah72-spec&repo=robotics-simulation-platform&theme=tokyonight&hide_border=true)

[🌐 Portfolio](https://marbdalftah72-spec.github.io/portfolio/) · [💼 LinkedIn](https://www.linkedin.com/in/ammar-abdelfttah-4279b0325/) · [🐙 GitHub Profile](https://github.com/marbdalftah72-spec)
