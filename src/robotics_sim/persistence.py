"""Persistence: JSON files and a SQLite run store (stdlib only)."""
from __future__ import annotations

import json
import sqlite3
from pathlib import Path
from typing import Any

from .environment import World


def save_json(data: Any, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, sort_keys=True), encoding="utf-8")
    return path


def load_json(path: str | Path) -> Any:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def save_world(world: World, path: str | Path) -> Path:
    return save_json(world.to_dict(), path)


def load_world(path: str | Path) -> World:
    return World.from_dict(load_json(path))


def save_run(result_dict: dict, path: str | Path) -> Path:
    return save_json(result_dict, path)


class RunStore:
    """SQLite-backed store for simulation run summaries."""

    def __init__(self, db_path: str | Path):
        self.db_path = str(db_path)
        Path(self.db_path).parent.mkdir(parents=True, exist_ok=True)
        self._conn = sqlite3.connect(self.db_path)
        self._conn.row_factory = sqlite3.Row
        self._conn.execute(
            """CREATE TABLE IF NOT EXISTS runs (
                   id INTEGER PRIMARY KEY AUTOINCREMENT,
                   world TEXT NOT NULL,
                   reached_goal INTEGER NOT NULL,
                   steps_run INTEGER NOT NULL,
                   distance_travelled REAL NOT NULL,
                   collisions INTEGER NOT NULL,
                   battery_remaining REAL NOT NULL,
                   payload TEXT NOT NULL
               )""")
        self._conn.commit()

    def add_run(self, result_dict: dict) -> int:
        s = result_dict["summary"]
        cur = self._conn.execute(
            "INSERT INTO runs (world, reached_goal, steps_run, distance_travelled,"
            " collisions, battery_remaining, payload) VALUES (?,?,?,?,?,?,?)",
            (s["world"], int(s["reached_goal"]), s["steps_run"],
             s["distance_travelled"], s["collisions"], s["battery_remaining"],
             json.dumps(result_dict)))
        self._conn.commit()
        return int(cur.lastrowid)

    def list_runs(self, world: str | None = None) -> list[dict]:
        if world:
            rows = self._conn.execute(
                "SELECT id, world, reached_goal, steps_run, distance_travelled,"
                " collisions, battery_remaining FROM runs WHERE world=? ORDER BY id",
                (world,)).fetchall()
        else:
            rows = self._conn.execute(
                "SELECT id, world, reached_goal, steps_run, distance_travelled,"
                " collisions, battery_remaining FROM runs ORDER BY id").fetchall()
        return [dict(r) for r in rows]

    def get_run(self, run_id: int) -> dict | None:
        row = self._conn.execute("SELECT payload FROM runs WHERE id=?",
                                 (run_id,)).fetchone()
        return json.loads(row["payload"]) if row else None

    def best_run(self, world: str) -> dict | None:
        """Fewest collisions, then shortest distance, among goal-reaching runs."""
        row = self._conn.execute(
            "SELECT payload FROM runs WHERE world=? AND reached_goal=1"
            " ORDER BY collisions ASC, distance_travelled ASC LIMIT 1",
            (world,)).fetchone()
        return json.loads(row["payload"]) if row else None

    def count(self) -> int:
        return int(self._conn.execute("SELECT COUNT(*) FROM runs").fetchone()[0])

    def close(self) -> None:
        self._conn.close()

    def __enter__(self) -> "RunStore":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
