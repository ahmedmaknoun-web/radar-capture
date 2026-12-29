from __future__ import annotations

import argparse
import json
from pathlib import Path

from .engine import RadarEngine

# Same approaching objects as RadarEngine.load_demo_scenario(), expressed as
# per-frame sensor measurements for the C++ tracking core:
# (kind, x, y, vx, vy, altitude, shoe_tag, source)
_DEMO_BODIES = [
    ("plane", -3700, 1000, 72, -18, 850, None, "ADS-B simulation"),
    ("drone", 2600, 2100, -11, -8, 90, None, "RF/camera simulation"),
    ("car", 3300, -900, -16, 4, 0, None, "ground sensor simulation"),
    ("person", 420, -260, -1.1, 0.7, 0, "SHOE-FRIEND-001", "shoe Capture tag"),
    ("person", -610, 380, 1.0, -0.6, 0, None, "perimeter sensor simulation"),
]


def run_cpp_demo(config_path: Path, frames: int = 10) -> dict:
    """Run the demo scenario through the C++17 Kalman tracking core."""
    from .cpp_bridge import CppTracker

    config = json.loads(config_path.read_text(encoding="utf-8"))
    bodies = [list(body) for body in _DEMO_BODIES]
    alerts: list[dict] = []
    steps: list[dict] = []
    result: dict = {}
    with CppTracker(config.get("authorized_shoe_tags", []), config=config) as tracker:
        for x, y, pressure, tag in [
            (-0.75, 0.25, 0.9, "SHOE-FRIEND-001"),
            (1.25, -0.75, 0.95, None),
        ]:
            step = tracker.detect_step(x, y, pressure, tag)
            if step:
                steps.append(step)
        for frame in range(frames + 1):
            measurements = [
                {
                    "kind": kind,
                    "x_m": x,
                    "y_m": y,
                    "altitude_m": altitude,
                    "shoe_tag_id": tag,
                    "source": source,
                }
                for kind, x, y, _vx, _vy, altitude, tag, source in bodies
            ]
            result = tracker.update(0.0 if frame == 0 else 1.0, measurements)
            alerts.extend(result.get("alerts", []))
            for body in bodies:
                body[1] += body[3]
                body[2] += body[4]
    tracks = result.get("tracks", [])
    return {
        "engine": "cpp17-kalman",
        "elapsed_seconds": result.get("elapsed_seconds"),
        "radar_radius_m": config.get("radar_radius_m", 4000),
        "warning_radius_m": config.get("warning_radius_m", 2000),
        "critical_radius_m": config.get("critical_radius_m", 500),
        "tracks": tracks,
        "recent_steps": steps,
        "alerts": alerts,
        "counts": {
            "detected": len(tracks),
            "friend": sum(t["classification"] == "friend" for t in tracks),
            "unknown": sum(t["classification"] == "unknown" for t in tracks),
            "floor_steps": len(steps),
        },
    }


def run_jamming_demo(frames: int = 6) -> dict:
    """Simulate a receive-only RF interference source east of the site.

    Eight passive sensor nodes on a 500 m ring report spectrum noise floor,
    GPS quality, and link packet loss; the detector scores the evidence,
    debounces it, and estimates the interference bearing. Detection and
    alerting only — nothing is transmitted.
    """
    import math

    from .jamming import JammingDetector, RfSensorNode, simulate_jammer

    nodes = [
        RfSensorNode(
            f"RF-{index:02d}",
            500.0 * math.sin(math.radians(index * 45)),
            500.0 * math.cos(math.radians(index * 45)),
        )
        for index in range(8)
    ]
    detector = JammingDetector(nodes)
    history = []
    for frame in range(frames):
        # Interference appears at frame 1, 800 m east of the site.
        power = -30.0 if frame >= 1 else -200.0
        result = detector.update(
            simulate_jammer(nodes, 800.0, 0.0, power_dbm=power, timestamp=float(frame))
        )
        history.append(
            {
                "frame": frame,
                "level": result.level,
                "score": round(result.score, 3),
                "bearing_deg": result.bearing_deg,
                "bearing_confidence": round(result.bearing_confidence, 3),
            }
        )
    return {
        "engine": "rf-jamming-detection",
        "sensor_nodes": len(nodes),
        "simulated_source": {"x_m": 800.0, "y_m": 0.0, "note": "simulation only"},
        "history": history,
        "alerts": detector.alerts,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Radar Capture demo")
    parser.add_argument(
        "--cpp",
        action="store_true",
        help="run through the C++17 tracking core instead of the Python engine",
    )
    parser.add_argument(
        "--scenario", metavar="NAME",
        help="run a named V3 scenario (see --list-scenarios) for --seconds",
    )
    parser.add_argument("--seconds", type=float, default=30.0,
                        help="simulation seconds for --scenario (default 30)")
    parser.add_argument("--list-scenarios", action="store_true",
                        help="list available V3 scenarios and exit")
    parser.add_argument(
        "--jamming",
        action="store_true",
        help="run the defensive RF jamming-detection simulation",
    )
    args = parser.parse_args()
    if args.list_scenarios:
        from .scenarios import list_scenarios
        for scenario in list_scenarios():
            print(f"{scenario['name']:22s} {scenario['title']} "
                  f"({scenario['duration_s']:.0f}s, "
                  f"{scenario['track_count']} tracks)")
        return
    if args.scenario:
        from .eventlog import EventLog
        from .scenarios import SimulationRunner
        if not 0 < args.seconds <= 3600:
            parser.error("--seconds must be within (0, 3600]")
        runner = SimulationRunner(event_log=EventLog(),
                                  scenario_name=args.scenario)
        snap = runner.snapshot()
        remaining = args.seconds
        while remaining > 0:
            step = min(1.0, remaining)
            snap = runner.tick(step)
            remaining -= step
        print(json.dumps(snap, indent=2))
        return
    if args.jamming:
        print(json.dumps(run_jamming_demo(), indent=2))
        return
    config = Path(__file__).resolve().parents[1] / "config.json"
    if args.cpp:
        print(json.dumps(run_cpp_demo(config), indent=2))
        return
    engine = RadarEngine.from_config_file(config)
    engine.load_demo_scenario()
    for _ in range(10):
        engine.tick(1.0)
    print(json.dumps(engine.snapshot(), indent=2))


if __name__ == "__main__":
    main()
