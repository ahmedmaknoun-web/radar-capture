from __future__ import annotations

import json
from itertools import count
from pathlib import Path
from typing import Iterable

from .models import Alert, Classification, SensorTile, StepEvent, Track, TrackKind
from .validation import (
    MAX_PRESSURE, bounded_int, coordinate, finite_float,
    dt_seconds as _validate_dt,
    optional_text, require_mapping, string_list, track_kind,
)

DEFAULT_CONFIG = {
    "radar_radius_m": 4000,
    "warning_radius_m": 2000,
    "critical_radius_m": 500,
    "floor": {
        "columns": 12,
        "rows": 8,
        "tile_size_m": 0.5,
        "origin_x_m": -3.0,
        "origin_y_m": -2.0,
        "pressure_threshold": 0.35,
    },
    "authorized_shoe_tags": ["SHOE-FRIEND-001", "SHOE-FRIEND-002"],
}


class RadarEngine:
    """Sensor-fusion core for the Radar Capture prototype.

    This is a software model. It accepts tracks from a simulator or, later,
    from real adapters such as ADS-B, cameras, RF drone detectors, ground
    radar, and floor nodes. It does not itself transmit radar energy.
    """

    def __init__(self, config: dict | None = None) -> None:
        if config is not None:
            require_mapping("config", config)
        cfg = {**DEFAULT_CONFIG, **(config or {})}
        floor_cfg = cfg.get("floor", {})
        require_mapping("config.floor", floor_cfg)
        cfg["floor"] = {**DEFAULT_CONFIG["floor"], **floor_cfg}
        self.config = cfg
        self.radar_radius_m = finite_float(
            "radar_radius_m", cfg["radar_radius_m"], 1.0, 1_000_000.0)
        self.warning_radius_m = finite_float(
            "warning_radius_m", cfg["warning_radius_m"], 1.0, 1_000_000.0)
        self.critical_radius_m = finite_float(
            "critical_radius_m", cfg["critical_radius_m"], 1.0, 1_000_000.0)
        if not (0 < self.critical_radius_m < self.warning_radius_m < self.radar_radius_m):
            raise ValueError("alert radii must satisfy 0 < critical < warning < radar")

        self.authorized_shoe_tags = set(
            string_list("authorized_shoe_tags",
                        cfg.get("authorized_shoe_tags", [])))
        self.tracks: dict[str, Track] = {}
        self.alerts: list[Alert] = []
        self.step_events: list[StepEvent] = []
        self.elapsed_seconds = 0.0
        self._ids = count(1)
        self.tiles = self._build_tiles(cfg["floor"])
        self.pressure_threshold = finite_float(
            "floor.pressure_threshold", cfg["floor"]["pressure_threshold"],
            0.0, MAX_PRESSURE)

    @classmethod
    def from_config_file(cls, path: str | Path) -> "RadarEngine":
        try:
            raw = Path(path).read_text(encoding="utf-8")
        except OSError as exc:
            raise ValueError(f"cannot read config file {path}: {exc}") from exc
        try:
            data = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise ValueError(f"config file {path} is not valid JSON: {exc}") from exc
        return cls(require_mapping("config", data))

    def _build_tiles(self, floor: dict) -> list[SensorTile]:
        columns = bounded_int("floor.columns", floor["columns"], 1, 200)
        rows = bounded_int("floor.rows", floor["rows"], 1, 200)
        size = finite_float("floor.tile_size_m", floor["tile_size_m"], 0.01, 100.0)
        origin_x = coordinate("floor.origin_x_m", floor["origin_x_m"])
        origin_y = coordinate("floor.origin_y_m", floor["origin_y_m"])
        tiles: list[SensorTile] = []
        for row in range(rows):
            for column in range(columns):
                tiles.append(
                    SensorTile(
                        tile_id=f"TILE-R{row:02d}-C{column:02d}",
                        row=row,
                        column=column,
                        center_x_m=origin_x + (column + 0.5) * size,
                        center_y_m=origin_y + (row + 0.5) * size,
                        size_m=size,
                    )
                )
        return tiles

    def classify(
        self, shoe_tag_id: str | None, kind: str = "person"
    ) -> Classification:
        """Authorized shoe tag on a person = friend/blue; else unknown/red."""
        if kind == "person" and shoe_tag_id in self.authorized_shoe_tags:
            return "friend"
        return "unknown"

    def add_track(self, track: Track) -> Track:
        if not isinstance(track, Track):
            raise ValueError(f"track must be a Track, got {type(track).__name__}")
        if track.track_id in self.tracks:
            raise ValueError(f"duplicate track_id: {track.track_id}")
        self.tracks[track.track_id] = track
        self._evaluate_track(track)
        return track

    def spawn(
        self,
        kind: TrackKind,
        x_m: float,
        y_m: float,
        vx_mps: float = 0.0,
        vy_mps: float = 0.0,
        altitude_m: float = 0.0,
        shoe_tag_id: str | None = None,
        source: str = "simulation",
    ) -> Track:
        kind = track_kind(kind)  # type: ignore[assignment]
        # Skip ids already taken by manually added tracks (add_track), so
        # spawn() never fails with a duplicate-id error it created itself.
        track_id = f"{kind.upper()}-{next(self._ids):03d}"
        while track_id in self.tracks:
            track_id = f"{kind.upper()}-{next(self._ids):03d}"
        track = Track(
            track_id=track_id,
            kind=kind,
            x_m=x_m, y_m=y_m, vx_mps=vx_mps, vy_mps=vy_mps,
            altitude_m=altitude_m, shoe_tag_id=shoe_tag_id, source=source,
        )
        return self.add_track(track)

    def alert_level_for_distance(self, distance_m: float) -> str | None:
        distance_m = finite_float("distance_m", distance_m, 0.0, 1e9)
        if distance_m > self.radar_radius_m:
            return None
        if distance_m <= self.critical_radius_m:
            return "critical"
        if distance_m <= self.warning_radius_m:
            return "warning"
        return "detected"

    def _evaluate_track(self, track: Track) -> Alert | None:
        level = self.alert_level_for_distance(track.distance_m)
        if level == track.last_alert_level:
            return None
        previous = track.last_alert_level
        track.last_alert_level = level
        if level is None:
            return None
        # Alert when entering the 4 km area or crossing inward. Also alert on
        # first observation inside a zone. Do not spam while staying in it.
        order = {"detected": 1, "warning": 2, "critical": 3}
        if previous is not None and order[level] < order[previous]:
            return None
        classification = self.classify(track.shoe_tag_id, track.kind)
        label = "Friend" if classification == "friend" else "Unknown"
        alert = Alert(
            level=level,  # type: ignore[arg-type]
            message=(
                f"{label} {track.kind} {track.track_id} at "
                f"{track.distance_m:.0f} m ({level} zone)"
            ),
            track_id=track.track_id,
            kind=track.kind,
            classification=classification,
            distance_m=round(track.distance_m, 2),
            x_m=round(track.x_m, 2),
            y_m=round(track.y_m, 2),
        )
        self.alerts.append(alert)
        return alert

    def tick(self, dt_seconds: float = 1.0) -> list[Alert]:
        dt = _validate_dt(dt_seconds)
        self.elapsed_seconds += dt
        new_alerts: list[Alert] = []
        for track in list(self.tracks.values()):
            track.advance(dt)
            alert = self._evaluate_track(track)
            if alert:
                new_alerts.append(alert)
        return new_alerts

    def tile_at(self, x_m: float, y_m: float) -> SensorTile | None:
        return next((tile for tile in self.tiles if tile.contains(x_m, y_m)), None)

    def detect_step(
        self,
        x_m: float,
        y_m: float,
        pressure: float = 1.0,
        shoe_tag_id: str | None = None,
    ) -> StepEvent | None:
        """Register a footstep from a smart floor tile.

        Coordinates are local metres relative to the building centre. A
        pressure below threshold is treated as noise/vibration and ignored.
        """
        x_m = coordinate("x_m", x_m)
        y_m = coordinate("y_m", y_m)
        pressure = finite_float("pressure", pressure, 0.0, MAX_PRESSURE)
        shoe_tag_id = optional_text("shoe_tag_id", shoe_tag_id)
        if pressure < self.pressure_threshold:
            return None
        tile = self.tile_at(x_m, y_m)
        if tile is None:
            return None
        classification = self.classify(shoe_tag_id)
        event = StepEvent(
            tile_id=tile.tile_id,
            row=tile.row,
            column=tile.column,
            x_m=tile.center_x_m,
            y_m=tile.center_y_m,
            pressure=pressure,
            shoe_tag_id=shoe_tag_id,
            classification=classification,
        )
        self.step_events.append(event)
        label = "Friend" if classification == "friend" else "Unknown"
        self.alerts.append(
            Alert(
                level="floor_step",
                message=f"{label} footstep on {tile.tile_id} at ({tile.center_x_m:.2f}, {tile.center_y_m:.2f}) m",
                kind="person",
                classification=classification,
                distance_m=round((tile.center_x_m**2 + tile.center_y_m**2) ** 0.5, 2),
                x_m=tile.center_x_m,
                y_m=tile.center_y_m,
            )
        )
        return event

    def detected_tracks(self) -> list[Track]:
        return [t for t in self.tracks.values() if t.distance_m <= self.radar_radius_m]

    def snapshot(self) -> dict:
        detected = self.detected_tracks()
        return {
            "elapsed_seconds": round(self.elapsed_seconds, 2),
            "radar_radius_m": self.radar_radius_m,
            "warning_radius_m": self.warning_radius_m,
            "critical_radius_m": self.critical_radius_m,
            "tracks": [t.to_dict(self.classify(t.shoe_tag_id, t.kind)) for t in detected],
            "tiles": [tile.to_dict() for tile in self.tiles],
            "recent_steps": [event.to_dict() for event in self.step_events[-50:]],
            "alerts": [alert.to_dict() for alert in self.alerts[-100:]],
            "counts": {
                "detected": len(detected),
                "friend": sum(self.classify(t.shoe_tag_id, t.kind) == "friend" for t in detected),
                "unknown": sum(self.classify(t.shoe_tag_id, t.kind) == "unknown" for t in detected),
                "floor_steps": len(self.step_events),
            },
        }

    def load_demo_scenario(self) -> None:
        """Load one of each target type approaching from inside/near 4 km."""
        self.spawn("plane", -3700, 1000, 72, -18, altitude_m=850, source="ADS-B simulation")
        self.spawn("drone", 2600, 2100, -11, -8, altitude_m=90, source="RF/camera simulation")
        self.spawn("car", 3300, -900, -16, 4, source="ground sensor simulation")
        self.spawn(
            "person", 420, -260, -1.1, 0.7,
            shoe_tag_id="SHOE-FRIEND-001", source="shoe Capture tag",
        )
        self.spawn("person", -610, 380, 1.0, -0.6, source="perimeter sensor simulation")
        self.detect_step(-0.75, 0.25, pressure=0.9, shoe_tag_id="SHOE-FRIEND-001")
        self.detect_step(1.25, -0.75, pressure=0.95, shoe_tag_id=None)
