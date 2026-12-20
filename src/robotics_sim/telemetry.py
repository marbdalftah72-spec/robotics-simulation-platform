"""Telemetry recording and aggregate statistics."""
from __future__ import annotations

import statistics
from dataclasses import dataclass, field
from typing import Any


@dataclass
class TelemetryFrame:
    step: int
    time: float
    x: float
    y: float
    theta: float
    linear_velocity: float
    angular_velocity: float
    battery: float
    clearance: float
    min_lidar: float
    collided: bool = False

    def to_dict(self) -> dict[str, Any]:
        return dict(vars(self))


@dataclass
class TelemetryRecorder:
    frames: list[TelemetryFrame] = field(default_factory=list)

    def record(self, frame: TelemetryFrame) -> None:
        self.frames.append(frame)

    def __len__(self) -> int:
        return len(self.frames)

    def summary(self) -> dict[str, Any]:
        if not self.frames:
            return {"frames": 0}
        speeds = [abs(f.linear_velocity) for f in self.frames]
        clearances = [f.clearance for f in self.frames]
        return {
            "frames": len(self.frames),
            "duration": self.frames[-1].time,
            "max_speed": max(speeds),
            "mean_speed": statistics.fmean(speeds),
            "min_clearance": min(clearances),
            "mean_clearance": statistics.fmean(clearances),
            "collision_frames": sum(1 for f in self.frames if f.collided),
            "battery_start": self.frames[0].battery,
            "battery_end": self.frames[-1].battery,
            "battery_used": self.frames[0].battery - self.frames[-1].battery,
            "final_pose": {"x": self.frames[-1].x, "y": self.frames[-1].y,
                           "theta": self.frames[-1].theta},
        }

    def to_dicts(self) -> list[dict[str, Any]]:
        return [f.to_dict() for f in self.frames]
