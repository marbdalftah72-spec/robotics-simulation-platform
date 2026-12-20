# Built-in scenarios

| Name | Size | Obstacles | Character |
|---|---|---|---|
| `warehouse` | 20×16 | 12 shelf boxes | aisle navigation between shelf rows |
| `corridor` | 18×16 | 12 wall boxes | staggered walls forcing an S-route |
| `maze` | 20×16 | 13 wall boxes | offset segments, several dead ends |
| `open_field` | 18×14 | 3 circles | sparse round obstacles, near-straight route |
| `dock` | 20×17 | 6 containers/barrels | central gap between container rows |

All five are validated (start/goal free, goal reachable) and, with the
default robot and pure-pursuit controller, reach the goal within 600 steps
at `dt=0.1` with zero collisions — see `benchmark`.

## Designing your own

- Keep start/goal at least `RobotSpec.radius` (0.25 m) from walls/obstacles.
- Leave gaps of at least ~0.6 m between obstacles: the planner inflates by
  the robot radius on a 0.5 m grid, so narrower gaps may read as blocked.
- Use `validate` before running: it reports coded issues (W001–W010),
  including unreachable goals.
- Box obstacles use `radius` as the half-extent (a 1.0 box is 2×2 m).

Example JSON world (loadable via `load_world_file`):

```json
{
  "name": "lab", "width": 20, "height": 12, "description": "test lab",
  "start": {"x": 1, "y": 1, "theta": 0},
  "goal": {"x": 18, "y": 10, "theta": 0},
  "obstacles": [
    {"x": 5, "y": 5, "radius": 1.0, "kind": "circle", "label": "pillar"},
    {"x": 12, "y": 8, "radius": 1.5, "kind": "box", "label": "bench"}
  ]
}
```
