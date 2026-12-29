from __future__ import annotations

from dataclasses import asdict, dataclass, field
from math import atan2, degrees, hypot
from typing import Literal

from .validation import (
    MAX_ALTITUDE_M, clean_text, coordinate, finite_float,
    dt_seconds as _validate_dt,
    optional_text, track_kind, velocity,
)

TrackKind = Literal["plane", "drone", "car", "person"]
Classification = Literal["friend", "unknown"]
AlertLevel = Literal["detected", "warning", "critical", "floor_step"]


@dataclass
class Track:
    """A moving object in local Cartesian coordinates, measured in metres.

    The protected building is at (0, 0). Positive x is east and positive y
    is north. Velocity is metres per second.
    """

    track_id: str
    kind: TrackKind
    x_m: float
    y_m: float
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    altitude_m: float = 0.0
    shoe_tag_id: str | None = None
    source: str = "simulation"
    last_alert_level: str | None = field(default=None, repr=False)

    def __post_init__(self) -> None:
        """Reject bad sensor data at the door (NaN, strings, absurd values)."""
        self.track_id = clean_text("track_id", self.track_id, max_len=100)
        self.kind = track_kind(self.kind)  # type: ignore[assignment]
        self.x_m = coordinate("x_m", self.x_m)
        self.y_m = coordinate("y_m", self.y_m)
        self.vx_mps = velocity("vx_mps", self.vx_mps)
        self.vy_mps = velocity("vy_mps", self.vy_mps)
        self.altitude_m = finite_float(
            "altitude_m", self.altitude_m, -500.0, MAX_ALTITUDE_M)
        self.shoe_tag_id = optional_text("shoe_tag_id", self.shoe_tag_id)
        self.source = clean_text("source", self.source, allow_empty=True)

    @property
    def distance_m(self) -> float:
        return hypot(self.x_m, self.y_m)

    @property
    def speed_mps(self) -> float:
        return hypot(self.vx_mps, self.vy_mps)

    @property
    def bearing_deg(self) -> float:
        """Compass bearing from the building to the track (0=N, 90=E)."""
        return (degrees(atan2(self.x_m, self.y_m)) + 360.0) % 360.0

    @property
    def heading_deg(self) -> float:
        if self.speed_mps == 0:
            return 0.0
        return (degrees(atan2(self.vx_mps, self.vy_mps)) + 360.0) % 360.0

    def advance(self, dt_seconds: float) -> None:
        dt = _validate_dt(dt_seconds)
        self.x_m += self.vx_mps * dt
        self.y_m += self.vy_mps * dt

    def to_dict(self, classification: Classification) -> dict:
        data = asdict(self)
        data.pop("last_alert_level", None)
        # Display contract (GUI + renderer share it):
        #   plane = triangle, drone = cube, person = circle
        #   (blue friend / red unknown), car = orange circle.
        shape = {"plane": "triangle", "drone": "cube"}.get(self.kind, "circle")
        if self.kind == "car":
            color = "orange"
        elif self.kind == "plane":
            color = "cyan"
        elif self.kind == "drone":
            color = "magenta"
        else:
            color = "blue" if classification == "friend" else "red"
        data.update(
            classification=classification,
            color=color,
            shape=shape,
            distance_m=round(self.distance_m, 2),
            speed_mps=round(self.speed_mps, 2),
            bearing_deg=round(self.bearing_deg, 2),
            heading_deg=round(self.heading_deg, 2),
        )
        return data


@dataclass(frozen=True)
class SensorTile:
    tile_id: str
    row: int
    column: int
    center_x_m: float
    center_y_m: float
    size_m: float

    def __post_init__(self) -> None:
        if self.size_m <= 0:
            raise ValueError("tile size_m must be positive")

    def contains(self, x_m: float, y_m: float) -> bool:
        half = self.size_m / 2.0
        return (
            self.center_x_m - half <= x_m < self.center_x_m + half
            and self.center_y_m - half <= y_m < self.center_y_m + half
        )

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True)
class StepEvent:
    tile_id: str
    row: int
    column: int
    x_m: float
    y_m: float
    pressure: float
    shoe_tag_id: str | None
    classification: Classification

    @property
    def color(self) -> str:
        return "blue" if self.classification == "friend" else "red"

    def to_dict(self) -> dict:
        data = asdict(self)
        data["color"] = self.color
        return data


@dataclass(frozen=True)
class Alert:
    level: AlertLevel
    message: str
    track_id: str | None = None
    kind: str | None = None
    classification: Classification | None = None
    distance_m: float | None = None
    x_m: float | None = None
    y_m: float | None = None

    def to_dict(self) -> dict:
        return asdict(self)
