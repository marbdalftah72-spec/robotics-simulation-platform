# API reference

## `RoboticsAPI(spec=None)`

| Method | Returns |
|---|---|
| `list_scenarios()` | list of `{name, description, width, height, obstacles}` |
| `create_world(name, width, height, obstacles, start, goal, description)` | world dict |
| `load_scenario(name)` / `get_world(name)` / `list_worlds()` | world dict / `World` / names |
| `plan(name, algorithm="astar", resolution=0.5, shortcut=True)` | `{found, cost, length, explored, waypoints, shortcut_waypoints, shortcut_length}` |
| `compare_planners(name)` | `{astar: …, dijkstra: …, bfs: …}` plan dicts |
| `trajectory(name, algorithm, max_speed)` | timed `{x, y, speed, time, heading}` points |
| `smooth(name, algorithm)` | Chaikin-smoothed waypoint dicts |
| `run(name, steps, controller, planner, dt, seed)` | full run dict (summary/config/spec/waypoints/telemetry) |
| `run_scenario(name, steps, **kwargs)` | load + run a built-in scenario |
| `benchmark(steps=600)` | summary dict per built-in scenario |
| `sense(name, pose=None)` | `{lidar, detections, clearance}` at a pose |
| `validate(name)` | `{valid, issues:[{code, severity, message}]}` |
| `save_run(result, path)` / `load_run(path)` | JSON persistence |
| `save_world(name, path)` / `load_world_file(path)` | world JSON persistence |
| `report_markdown(result=None)` | Markdown report (defaults to last run) |
| `telemetry_csv(result=None)` | CSV telemetry |
| `render(name, with_path=True)` | ASCII map string |

Controllers: `pure_pursuit`, `go_to_goal`. Planners: `astar`, `dijkstra`, `bfs`.
Unknown names raise `ValueError`.

## Lower-level modules

- `models`: `Vec2`, `Pose`, `RobotSpec`, `Obstacle`, `Waypoint`, `Command`,
  `RobotState`, `SimConfig`, `normalize_angle` — all with `to_dict`/`from_dict`
  where applicable.
- `geometry`: `ray_circle_distance`, `ray_box_distance`,
  `point_segment_distance`, `segments_intersect`, `point_in_polygon`,
  `transform_point` / `inverse_transform_point`, `interpolate_pose`, …
- `physics`: `integrate_pose`, `step`, `wheel_speeds`,
  `command_from_wheels`, `apply_acceleration_limits`, `stopping_distance`.
- `sensors`: `lidar_scan`, `cast_ray`, `camera_detections`, `Imu`.
- `pathfinding`: `astar`, `dijkstra`, `bfs`, `plan_path` → `PathResult`.
- `planning`: `shortcut_path`, `smooth_path`, `resample_path`,
  `build_trajectory`, `path_length`, `curvature`.
- `controllers`: `PID`, `GoToGoal`, `PurePursuit`, `avoidance_command`.
- `simulation`: `Simulation(world, spec, config).run(steps)`,
  `.step_once()`, `.snapshot()` → `SimulationResult.summary()/to_dict()`.
- `validation`: `validate_world`, `validate_spec`, `validate_config`,
  `validate_all` → `ValidationReport`.
- `persistence`: `save_json/load_json`, `save_world/load_world`, `RunStore`.
- `reporting`: `markdown_report`, `telemetry_csv`, `comparison_table`,
  `render_ascii`.
