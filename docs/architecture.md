# Architecture

## Layers

1. **Models** (`models.py`) — immutable value objects: `Vec2`, `Pose`,
   `RobotSpec`, `Obstacle`, `Waypoint`, `Command`, `RobotState`, `SimConfig`.
   Everything else depends on these; they depend on nothing.
2. **Geometry & environment** (`geometry.py`, `environment.py`) — angle and
   intersection maths, the bounded `World`, clearance queries and the
   occupancy grid used by planners.
3. **Physics & sensors** (`physics.py`, `sensors.py`) — exact arc
   integration for differential drive, acceleration/speed limits, collision
   response, lidar ray-casting against circles/boxes/walls, camera FOV
   detections and a seeded-noise IMU.
4. **Planning & control** (`pathfinding.py`, `planning.py`, `controllers.py`)
   — A*/Dijkstra/BFS on the occupancy grid (8-connected, no corner cutting),
   line-of-sight shortcutting, Chaikin smoothing, resampling, trapezoidal
   speed profiles, PID, go-to-goal and pure-pursuit controllers, plus a
   lidar-based avoidance override.
5. **Simulation** (`simulation.py`, `telemetry.py`) — deterministic stepping:
   plan once, then per tick compute a command, apply avoidance, integrate
   physics, record telemetry and events. Same seed ⇒ same run.
6. **Services** (`validation.py`, `persistence.py`, `reporting.py`,
   `scenarios.py`) — coded validation issues, JSON + SQLite storage,
   Markdown/CSV reports and ASCII rendering, built-in worlds.
7. **Interfaces** (`api.py`, `cli.py`) — `RoboticsAPI` facade and the
   `robotics-sim` argparse CLI. Both are thin wrappers over the layers above.

## Design decisions

- **Stdlib only.** No numpy/scipy: grid search uses `heapq`, storage uses
  `sqlite3`/`json`, tests use `unittest`.
- **Determinism.** All noise comes from `random.Random(seed)`; the default
  lidar noise is zero so benchmark results are exactly reproducible.
- **Collision model.** The robot is a disc of `RobotSpec.radius`; a step whose
  candidate pose collides is rejected (robot stays, velocity zeroes,
  collision counter increments). Planners inflate obstacles by the same
  radius, so planned paths are executable.
- **Units.** Metres, radians, seconds throughout. Grid resolution defaults
  to 0.5 m; simulation `dt` defaults to 0.1 s.

## Data flow (one run)

```
World ──► plan_path (A*) ──► shortcut_path ──► tracking path
  ▲                                               │
  │                                               ▼
  └──── physics.step ◄── avoidance ◄── pure-pursuit command
              │
              └──► telemetry frame + events ──► summary / report / store
```
