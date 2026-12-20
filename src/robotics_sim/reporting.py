"""Reporting: Markdown summaries, CSV telemetry, ASCII world rendering."""
from __future__ import annotations

import csv
import io

from .environment import World
from .models import Vec2


def markdown_report(result_dict: dict) -> str:
    s = result_dict["summary"]
    tele = s.get("telemetry", {})
    lines = [
        f"# Simulation report: {s['world']}",
        "",
        f"- Reached goal: **{'yes' if s['reached_goal'] else 'no'}**",
        f"- Steps run: {s['steps_run']} ({s['simulated_time']} s simulated)",
        f"- Distance travelled: {s['distance_travelled']} m "
        f"(planned {s['planned_path_length']} m)",
        f"- Final goal distance: {s['goal_distance']} m",
        f"- Collisions: {s['collisions']}",
        f"- Battery remaining: {s['battery_remaining']}%",
    ]
    if tele.get("frames"):
        lines += [
            f"- Max speed: {tele['max_speed']:.3f} m/s",
            f"- Mean speed: {tele['mean_speed']:.3f} m/s",
            f"- Minimum clearance: {tele['min_clearance']:.3f} m",
        ]
    if s.get("events"):
        lines += ["", "## Events", ""]
        lines += [f"- step {e['step']}: `{e['kind']}` — {e['message']}"
                  for e in s["events"]]
    lines.append("")
    return "\n".join(lines)


def telemetry_csv(result_dict: dict) -> str:
    frames = result_dict.get("telemetry", [])
    if not frames:
        return ""
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=list(frames[0].keys()))
    writer.writeheader()
    writer.writerows(frames)
    return buf.getvalue()


def comparison_table(summaries: list[dict]) -> str:
    header = "| World | Reached | Steps | Distance (m) | Collisions | Battery % |"
    sep = "|---|---|---:|---:|---:|---:|"
    rows = [f"| {s['world']} | {'yes' if s['reached_goal'] else 'no'} | "
            f"{s['steps_run']} | {s['distance_travelled']} | {s['collisions']} | "
            f"{s['battery_remaining']} |" for s in summaries]
    return "\n".join([header, sep, *rows])


def render_ascii(world: World, path=None, robot: Vec2 | None = None,
                 cols: int = 40) -> str:
    """ASCII map: '#' obstacle, 'S' start, 'G' goal, '*' path, 'R' robot."""
    rows = max(5, int(cols * world.height / world.width / 2))
    path_cells = set()
    if path:
        for p in path:
            path_cells.add((int(p.x / world.width * cols),
                            int(p.y / world.height * rows)))
    lines = []
    for r in range(rows - 1, -1, -1):
        chars = []
        for c in range(cols):
            centre = Vec2((c + 0.5) / cols * world.width,
                          (r + 0.5) / rows * world.height)
            ch = "."
            if any(o.contains(centre) for o in world.obstacles):
                ch = "#"
            elif (c, r) in path_cells:
                ch = "*"
            if int(world.start.x / world.width * cols) == c and \
                    int(world.start.y / world.height * rows) == r:
                ch = "S"
            if int(world.goal.x / world.width * cols) == c and \
                    int(world.goal.y / world.height * rows) == r:
                ch = "G"
            if robot is not None and int(robot.x / world.width * cols) == c and \
                    int(robot.y / world.height * rows) == r:
                ch = "R"
            chars.append(ch)
        lines.append("".join(chars))
    return "\n".join(lines)
