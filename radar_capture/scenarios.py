"""Simulation scenarios + the V3 simulation runner.

A scenario is a timed script: tracks spawn, change velocity
(manoeuvres), feet hit the smart floor, and a simulated RF interference
source switches on/off -- all on simulation time, deterministically.
:class:`SimulationRunner` fuses the :class:`RadarEngine`, the passive
RF jamming detector and the persistent :class:`EventLog` into one
snapshot the GUI / renderer consume.

Everything here is simulation.  No sensor is read and nothing is
transmitted; the "jammer" only fabricates the observations passive
receivers *would* report, so the defensive detector can be exercised.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

from .engine import RadarEngine
from .eventlog import EventLog
from .jamming import JammingDetector, RfSensorNode, simulate_jammer
from .validation import dt_seconds as _validate_dt, finite_float, track_kind

FRIEND_TAG = "SHOE-FRIEND-001"
FRIEND_TAG_2 = "SHOE-FRIEND-002"


@dataclass(frozen=True)
class SpawnSpec:
    at_s: float
    label: str
    kind: str
    x_m: float
    y_m: float
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    altitude_m: float = 0.0
    shoe_tag_id: str | None = None
    source: str = "simulation"


@dataclass(frozen=True)
class ManoeuvreSpec:
    at_s: float
    label: str          # SpawnSpec.label of the track to steer
    vx_mps: float
    vy_mps: float


@dataclass(frozen=True)
class FloorStepSpec:
    at_s: float
    x_m: float
    y_m: float
    pressure: float = 0.9
    shoe_tag_id: str | None = None


@dataclass(frozen=True)
class JammerSpec:
    at_s: float
    enabled: bool
    x_m: float = 850.0
    y_m: float = 150.0
    power_dbm: float = -30.0


@dataclass(frozen=True)
class Scenario:
    name: str
    title: str
    description: str
    duration_s: float
    spawns: tuple[SpawnSpec, ...] = ()
    manoeuvres: tuple[ManoeuvreSpec, ...] = ()
    floor_steps: tuple[FloorStepSpec, ...] = ()
    jammer_events: tuple[JammerSpec, ...] = ()

    def to_dict(self) -> dict:
        return {
            "name": self.name, "title": self.title,
            "description": self.description,
            "duration_s": self.duration_s,
            "track_count": len(self.spawns),
        }


def _floor_walk(start_s: float, tag: str | None, *, reverse: bool = False,
                count: int = 6, gap_s: float = 1.6) -> tuple[FloorStepSpec, ...]:
    """A person walking across the smart floor, one tile at a time."""
    xs = [-2.75 + 0.5 * i for i in range(count)]
    if reverse:
        xs.reverse()
    return tuple(
        FloorStepSpec(start_s + i * gap_s, x, 0.25 if i % 2 == 0 else -0.25,
                      pressure=0.85 + 0.05 * (i % 3), shoe_tag_id=tag)
        for i, x in enumerate(xs)
    )


SCENARIOS: dict[str, Scenario] = {s.name: s for s in (
    Scenario(
        name="perimeter_watch",
        title="Perimeter Watch",
        description="Everyday mix: airliner crossing, two drones, two cars, "
                    "a tagged friend, an unknown person, floor footsteps, "
                    "then RF interference appears to the east.",
        duration_s=120,
        spawns=(
            SpawnSpec(0, "airliner", "plane", -3700, 1200, 95, -22, 850,
                      source="ADS-B simulation"),
            SpawnSpec(0, "drone-east", "drone", 2400, 1600, -30, -18, 90,
                      source="RF/camera simulation"),
            SpawnSpec(15, "drone-sw", "drone", -2600, -2200, 26, 20, 70,
                      source="RF/camera simulation"),
            SpawnSpec(0, "car-east", "car", 3400, -900, -52, 10,
                      source="ground sensor simulation"),
            SpawnSpec(8, "car-west", "car", -3300, -1400, 30, 9,
                      source="ground sensor simulation"),
            SpawnSpec(0, "friend", "person", 430, -260, -1.2, 0.7,
                      shoe_tag_id=FRIEND_TAG, source="shoe Capture tag"),
            SpawnSpec(0, "unknown", "person", -560, 330, 1.6, -0.9,
                      source="perimeter sensor simulation"),
        ),
        manoeuvres=(
            ManoeuvreSpec(20, "drone-east", -42, -26),
            ManoeuvreSpec(45, "airliner", 95, 14),
            ManoeuvreSpec(60, "unknown", 0.4, -1.5),
        ),
        floor_steps=(
            _floor_walk(2, FRIEND_TAG)
            + _floor_walk(16, None, reverse=True)
            + _floor_walk(34, FRIEND_TAG_2)
        ),
        jammer_events=(
            JammerSpec(10, True, 850, 150, -30),
            JammerSpec(70, False),
        ),
    ),
    Scenario(
        name="drone_swarm",
        title="Drone Swarm Approach",
        description="Six drones converge from the north-east, split at "
                    "2 km, and a weak interference source flickers on.",
        duration_s=110,
        spawns=tuple(
            SpawnSpec(i * 4, f"drone-{i+1}", "drone",
                      3000 - 260 * i, 2400 - 180 * i,
                      -24 - 3 * i, -17 - 2 * i, 60 + 15 * i,
                      source="RF/camera simulation")
            for i in range(6)
        ) + (
            SpawnSpec(0, "guard", "person", 180, -140, -0.8, 0.5,
                      shoe_tag_id=FRIEND_TAG, source="shoe Capture tag"),
            SpawnSpec(0, "car", "car", -2900, 700, 34, -6,
                      source="ground sensor simulation"),
        ),
        manoeuvres=tuple(
            ManoeuvreSpec(38 + i * 3, f"drone-{i+1}",
                          -34 + 9 * i, -30 + 7 * i)
            for i in range(6)
        ),
        floor_steps=_floor_walk(6, FRIEND_TAG),
        jammer_events=(
            JammerSpec(30, True, 1200, 900, -48),
            JammerSpec(52, False),
        ),
    ),
    Scenario(
        name="airport_approach",
        title="Airport Approach",
        description="Three aircraft on approach lanes, a service car and "
                    "tagged ground staff near the building.",
        duration_s=100,
        spawns=(
            SpawnSpec(0, "flight-1", "plane", -3900, 1500, 105, -26, 700,
                      source="ADS-B simulation"),
            SpawnSpec(12, "flight-2", "plane", -3900, 2100, 98, -30, 950,
                      source="ADS-B simulation"),
            SpawnSpec(25, "flight-3", "plane", 3600, 2600, -88, -34, 1100,
                      source="ADS-B simulation"),
            SpawnSpec(0, "service-car", "car", 900, -700, -14, 6,
                      source="ground sensor simulation"),
            SpawnSpec(0, "staff-1", "person", 240, 160, -0.9, -0.4,
                      shoe_tag_id=FRIEND_TAG, source="shoe Capture tag"),
            SpawnSpec(0, "staff-2", "person", -300, -220, 1.1, 0.6,
                      shoe_tag_id=FRIEND_TAG_2, source="shoe Capture tag"),
        ),
        manoeuvres=(ManoeuvreSpec(40, "service-car", 10, 12),),
        floor_steps=_floor_walk(4, FRIEND_TAG) + _floor_walk(22, FRIEND_TAG_2, reverse=True),
    ),
    Scenario(
        name="night_intrusion",
        title="Night Intrusion",
        description="Two unknown people and a low drone close in while "
                    "untagged footsteps cross the smart floor.",
        duration_s=140,
        spawns=(
            SpawnSpec(0, "intruder-1", "person", -1500, 900, 3.2, -1.9,
                      source="perimeter sensor simulation"),
            SpawnSpec(10, "intruder-2", "person", 1300, -1100, -2.8, 2.3,
                      source="perimeter sensor simulation"),
            SpawnSpec(5, "drone", "drone", 2100, 1500, -20, -14, 45,
                      source="RF/camera simulation"),
            SpawnSpec(0, "guard", "person", 120, 90, -0.6, -0.3,
                      shoe_tag_id=FRIEND_TAG, source="shoe Capture tag"),
        ),
        manoeuvres=(
            ManoeuvreSpec(50, "intruder-1", 2.2, -2.6),
            ManoeuvreSpec(55, "drone", -26, -6),
        ),
        floor_steps=_floor_walk(30, None) + _floor_walk(58, None, reverse=True),
    ),
    Scenario(
        name="vehicle_convoy",
        title="Vehicle Convoy",
        description="Four cars in convoy on the south road, an escorting "
                    "drone and an airliner overhead.",
        duration_s=110,
        spawns=tuple(
            SpawnSpec(0, f"car-{i+1}", "car", -3400 + 420 * i, -1500 + 60 * i,
                      46, 7, source="ground sensor simulation")
            for i in range(4)
        ) + (
            SpawnSpec(0, "escort", "drone", -3000, -1100, 44, 8, 80,
                      source="RF/camera simulation"),
            SpawnSpec(6, "airliner", "plane", 3800, 1800, -110, -18, 900,
                      source="ADS-B simulation"),
            SpawnSpec(0, "friend", "person", 350, 280, -1.0, -0.6,
                      shoe_tag_id=FRIEND_TAG, source="shoe Capture tag"),
        ),
        manoeuvres=(ManoeuvreSpec(55, "escort", 30, 22),),
        floor_steps=_floor_walk(10, FRIEND_TAG_2),
    ),
    Scenario(
        name="rf_jamming_incident",
        title="RF Jamming Incident",
        description="Interference ramps up north-east of the site: watch "
                    "the detector go suspected, then confirmed, then clear. "
                    "Detection only -- nothing is transmitted.",
        duration_s=100,
        spawns=(
            SpawnSpec(0, "drone", "drone", 1800, 1400, -16, -11, 85,
                      source="RF/camera simulation"),
            SpawnSpec(0, "car", "car", -2400, -900, 28, 8,
                      source="ground sensor simulation"),
            SpawnSpec(0, "friend", "person", 260, -180, -1.0, 0.6,
                      shoe_tag_id=FRIEND_TAG, source="shoe Capture tag"),
            SpawnSpec(20, "plane", "plane", -3800, 900, 100, -12, 800,
                      source="ADS-B simulation"),
        ),
        floor_steps=_floor_walk(8, FRIEND_TAG),
        jammer_events=(
            JammerSpec(6, True, 700, 700, -58),
            JammerSpec(18, True, 700, 700, -28),
            JammerSpec(48, True, 500, 900, -40),
            JammerSpec(62, False),
        ),
    ),
)}

DEFAULT_SCENARIO = "perimeter_watch"


def list_scenarios() -> list[dict]:
    return [scenario.to_dict() for scenario in SCENARIOS.values()]


def get_scenario(name: str) -> Scenario:
    if name not in SCENARIOS:
        raise ValueError(
            f"unknown scenario {name!r}; choose from {', '.join(SCENARIOS)}")
    return SCENARIOS[name]


@dataclass
class _JammerState:
    enabled: bool = False
    x_m: float = 850.0
    y_m: float = 150.0
    power_dbm: float = -30.0


class SimulationRunner:
    """Engine + jamming detector + event log, driven by a scenario."""

    def __init__(self, config: dict | None = None,
                 event_log: EventLog | None = None,
                 scenario_name: str = DEFAULT_SCENARIO) -> None:
        self.config = config
        self.event_log = event_log if event_log is not None else EventLog()
        self.rf_nodes = [
            RfSensorNode(f"RF-{i:02d}",
                         500.0 * math.sin(math.radians(i * 45)),
                         500.0 * math.cos(math.radians(i * 45)))
            for i in range(8)
        ]
        self.load_scenario(scenario_name, log=False)

    # -- lifecycle ---------------------------------------------------------

    def load_scenario(self, name: str, *, log: bool = True) -> dict:
        scenario = get_scenario(name)
        self.scenario = scenario
        self.engine = RadarEngine(self.config)
        self.detector = JammingDetector(self.rf_nodes)
        self.jammer = _JammerState()
        self.jamming: dict | None = None
        self._labels: dict[str, str] = {}
        self._trails: dict[str, deque] = {}
        self._steps: list[dict] = []
        self._alert_cursor = 0
        self._jammer_clock = 0.0
        self._finished_logged = False
        self._pending_spawns = sorted(scenario.spawns, key=lambda s: s.at_s)
        self._pending_manoeuvres = sorted(scenario.manoeuvres, key=lambda s: s.at_s)
        self._pending_steps = sorted(scenario.floor_steps, key=lambda s: s.at_s)
        self._pending_jammer = sorted(scenario.jammer_events, key=lambda s: s.at_s)
        self._apply_due(0.0)
        self._update_jamming(0.0)
        if log:
            self.event_log.record(
                "info", "scenario",
                f"Scenario loaded: {scenario.title}", sim_time_s=0.0)
        return scenario.to_dict()

    def reset(self) -> dict:
        return self.load_scenario(self.scenario.name)

    @property
    def sim_time_s(self) -> float:
        return self.engine.elapsed_seconds

    # -- scheduled items -----------------------------------------------------

    def _drain_engine_alerts(self) -> None:
        while self._alert_cursor < len(self.engine.alerts):
            alert = self.engine.alerts[self._alert_cursor]
            self._alert_cursor += 1
            self.event_log.record_alert(alert.to_dict(),
                                        sim_time_s=self.sim_time_s)

    def _apply_due(self, now_s: float) -> None:
        while self._pending_spawns and self._pending_spawns[0].at_s <= now_s:
            spec = self._pending_spawns.pop(0)
            track = self.engine.spawn(
                spec.kind, spec.x_m, spec.y_m, spec.vx_mps, spec.vy_mps,  # type: ignore[arg-type]
                altitude_m=spec.altitude_m, shoe_tag_id=spec.shoe_tag_id,
                source=spec.source)
            self._labels[spec.label] = track.track_id
            self.event_log.record(
                "info", "track",
                f"{track.kind} {track.track_id} appeared at "
                f"{track.distance_m:.0f} m ({spec.source})",
                sim_time_s=now_s, track_id=track.track_id, kind=track.kind,
                classification=self.engine.classify(track.shoe_tag_id, track.kind),
                distance_m=track.distance_m)
        while self._pending_manoeuvres and self._pending_manoeuvres[0].at_s <= now_s:
            spec = self._pending_manoeuvres.pop(0)
            track_id = self._labels.get(spec.label)
            track = self.engine.tracks.get(track_id) if track_id else None
            if track is not None:
                track.vx_mps, track.vy_mps = spec.vx_mps, spec.vy_mps
                self.event_log.record(
                    "info", "track",
                    f"{track.kind} {track.track_id} changed course to "
                    f"{track.heading_deg:.0f} deg at {track.speed_mps:.0f} m/s",
                    sim_time_s=now_s, track_id=track.track_id, kind=track.kind,
                    distance_m=track.distance_m)
        while self._pending_steps and self._pending_steps[0].at_s <= now_s:
            spec = self._pending_steps.pop(0)
            self._do_step(spec.x_m, spec.y_m, spec.pressure, spec.shoe_tag_id)
        while self._pending_jammer and self._pending_jammer[0].at_s <= now_s:
            spec = self._pending_jammer.pop(0)
            self._set_jammer(spec.enabled, spec.x_m, spec.y_m, spec.power_dbm,
                             source="scenario")
        self._drain_engine_alerts()

    def _do_step(self, x_m, y_m, pressure, shoe_tag_id) -> dict | None:
        event = self.engine.detect_step(x_m, y_m, pressure, shoe_tag_id)
        if event is None:
            return None
        data = event.to_dict()
        data["sim_time_s"] = round(self.sim_time_s, 3)
        self._steps.append(data)
        self._drain_engine_alerts()
        return data

    def _set_jammer(self, enabled, x_m, y_m, power_dbm, *, source: str) -> None:
        was = self.jammer.enabled
        self.jammer = _JammerState(bool(enabled), float(x_m), float(y_m),
                                   float(power_dbm))
        if enabled and not was:
            message = (f"Simulated RF interference source ON "
                       f"({power_dbm:.0f} dBm at 10 m reference)")
        elif enabled:
            message = f"Simulated RF interference changed ({power_dbm:.0f} dBm)"
        elif was:
            message = "Simulated RF interference source OFF"
        else:
            return
        self.event_log.record("info", "jamming", message,
                              sim_time_s=self.sim_time_s,
                              extra={"source": source})

    def _update_jamming(self, now_s: float) -> None:
        power = self.jammer.power_dbm if self.jammer.enabled else -200.0
        observations = simulate_jammer(
            self.rf_nodes, self.jammer.x_m, self.jammer.y_m,
            power_dbm=power, timestamp=now_s)
        assessment = self.detector.update(observations)
        self.jamming = assessment.to_dict()
        for alert in assessment.alerts:
            self.event_log.record_alert(alert, sim_time_s=now_s)

    # -- driving ---------------------------------------------------------------

    def tick(self, dt_seconds: float = 0.5) -> dict:
        """Advance simulation time (sub-stepped so schedules stay exact)."""
        remaining = _validate_dt(dt_seconds)
        while remaining > 1e-9:
            step = min(0.5, remaining)
            self.engine.tick(step)
            remaining -= step
            now = self.sim_time_s
            self._apply_due(now)
            self._jammer_clock += step
            if self._jammer_clock >= 1.0 - 1e-9:
                self._jammer_clock = 0.0
                self._update_jamming(now)
            for track in self.engine.tracks.values():
                trail = self._trails.setdefault(track.track_id, deque(maxlen=60))
                trail.append([round(track.x_m, 1), round(track.y_m, 1)])
        self._drain_engine_alerts()
        if (not self._finished_logged
                and self.sim_time_s >= self.scenario.duration_s):
            self._finished_logged = True
            self.event_log.record(
                "info", "scenario",
                f"Scenario '{self.scenario.title}' script finished "
                f"({self.scenario.duration_s:.0f} s); tracks keep moving",
                sim_time_s=self.sim_time_s)
        return self.snapshot()

    # -- manual controls (GUI buttons) -------------------------------------------

    def manual_spawn(self, kind: str) -> dict:
        kind = track_kind(kind)
        presets = {
            "plane": (-3800, 900, 88, -16, 800, None),
            "drone": (2400, 1900, -26, -17, 80, None),
            "car": (3200, -800, -38, 8, 0, None),
            "person": (-550, 320, 1.4, -0.8, 0, None),
        }
        x, y, vx, vy, alt, tag = presets[kind]
        track = self.engine.spawn(kind, x, y, vx, vy, altitude_m=alt,  # type: ignore[arg-type]
                                  shoe_tag_id=tag, source="manual (GUI)")
        self.event_log.record(
            "info", "control", f"Manual spawn: {kind} {track.track_id}",
            sim_time_s=self.sim_time_s, track_id=track.track_id, kind=kind,
            distance_m=track.distance_m)
        self._drain_engine_alerts()
        return track.to_dict(self.engine.classify(tag, kind))

    def manual_friend(self) -> dict:
        track = self.engine.spawn(
            "person", 430, -240, -1.1, 0.6, shoe_tag_id=FRIEND_TAG,
            source="manual (GUI), shoe Capture tag")
        self.event_log.record(
            "info", "control", f"Manual spawn: friend {track.track_id}",
            sim_time_s=self.sim_time_s, track_id=track.track_id, kind="person",
            classification="friend", distance_m=track.distance_m)
        self._drain_engine_alerts()
        return track.to_dict("friend")

    def manual_step(self, x_m, y_m, pressure=0.9, shoe_tag_id=None) -> dict | None:
        data = self._do_step(x_m, y_m, pressure, shoe_tag_id)
        if data is None:
            self.event_log.record(
                "info", "floor",
                "Floor step ignored (below pressure threshold or off-grid)",
                sim_time_s=self.sim_time_s)
        return data

    def manual_jammer(self, enabled: bool, x_m=850.0, y_m=150.0,
                      power_dbm=-30.0) -> dict:
        x = finite_float("x_m", x_m, -100_000, 100_000)
        y = finite_float("y_m", y_m, -100_000, 100_000)
        power = finite_float("power_dbm", power_dbm, -200, 30)
        self._set_jammer(bool(enabled), x, y, power, source="manual")
        return self.jammer_state()

    def jammer_state(self) -> dict:
        return {
            "simulated_source_enabled": self.jammer.enabled,
            "simulated_source_x_m": self.jammer.x_m,
            "simulated_source_y_m": self.jammer.y_m,
            "simulated_power_dbm": self.jammer.power_dbm,
            "assessment": self.jamming,
            "rf_nodes": [
                {"node_id": n.node_id, "x_m": n.x_m, "y_m": n.y_m}
                for n in self.rf_nodes
            ],
        }

    # -- snapshot ------------------------------------------------------------------

    def snapshot(self, *, event_limit: int = 120) -> dict:
        snap = self.engine.snapshot()
        for track in snap["tracks"]:
            track["trail"] = list(self._trails.get(track["track_id"], ()))
            track["zone"] = self.engine.alert_level_for_distance(
                track["distance_m"])
        snap["recent_steps"] = self._steps[-60:]
        snap["sim_time_s"] = round(self.sim_time_s, 3)
        snap["scenario"] = {
            **self.scenario.to_dict(),
            "finished": self.sim_time_s >= self.scenario.duration_s,
        }
        snap["jamming"] = self.jammer_state()
        snap["events"] = self.event_log.query(limit=event_limit)
        snap["event_stats"] = self.event_log.stats()
        snap["zones_m"] = {
            "detected": self.engine.radar_radius_m,
            "warning": self.engine.warning_radius_m,
            "critical": self.engine.critical_radius_m,
        }
        return snap
