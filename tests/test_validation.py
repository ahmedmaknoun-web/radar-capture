"""Bad data must raise ValueError, never crash or corrupt state."""
import json
import math
import tempfile
import unittest
from pathlib import Path

from radar_capture.engine import RadarEngine
from radar_capture.models import Track

BAD_NUMBERS = [float("nan"), float("inf"), -float("inf"), "100", None, True,
               [1], {"x": 1}]


class ValidationTests(unittest.TestCase):
    def setUp(self):
        self.engine = RadarEngine()

    def test_spawn_rejects_bad_numbers_and_kinds(self):
        for bad in BAD_NUMBERS:
            with self.assertRaises(ValueError):
                self.engine.spawn("drone", bad, 0)
            with self.assertRaises(ValueError):
                self.engine.spawn("drone", 0, 0, vx_mps=bad)
        for bad_kind in ("submarine", "", None, 42, "PLANE"):
            with self.assertRaises(ValueError):
                self.engine.spawn(bad_kind, 0, 0)
        self.assertEqual(len(self.engine.tracks), 0)  # nothing half-added

    def test_absurd_values_rejected(self):
        with self.assertRaises(ValueError):
            self.engine.spawn("plane", 10**9, 0)
        with self.assertRaises(ValueError):
            self.engine.spawn("plane", 0, 0, vx_mps=5000)   # > Mach 3
        with self.assertRaises(ValueError):
            self.engine.spawn("plane", 0, 0, altitude_m=100_000)
        with self.assertRaises(ValueError):
            self.engine.tick(-1)
        with self.assertRaises(ValueError):
            self.engine.tick(math.nan)
        with self.assertRaises(ValueError):
            self.engine.detect_step(0, 0, pressure=-1)
        with self.assertRaises(ValueError):
            self.engine.detect_step("x", 0)

    def test_track_direct_construction_validated(self):
        with self.assertRaises(ValueError):
            Track("", "drone", 0, 0)
        with self.assertRaises(ValueError):
            Track("X-1", "drone", math.inf, 0)
        ok = Track("X-1", "car", 100, 0)
        self.assertEqual(ok.to_dict("unknown")["color"], "orange")
        self.assertEqual(ok.to_dict("unknown")["shape"], "circle")

    def test_bad_config_rejected_clearly(self):
        for bad in ("not-a-dict", 42, ["x"]):
            with self.assertRaises(ValueError):
                RadarEngine(bad)
        with self.assertRaises(ValueError):
            RadarEngine({"radar_radius_m": "4000"})
        with self.assertRaises(ValueError):
            RadarEngine({"warning_radius_m": 9999})       # warning > radar
        with self.assertRaises(ValueError):
            RadarEngine({"floor": {"columns": 0}})
        with self.assertRaises(ValueError):
            RadarEngine({"floor": {"columns": 2.5}})
        with self.assertRaises(ValueError):
            RadarEngine({"authorized_shoe_tags": "SHOE-FRIEND-001"})
        with self.assertRaises(ValueError):
            RadarEngine({"authorized_shoe_tags": [42]})

    def test_config_file_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.json"
            bad.write_text("{not json")
            with self.assertRaises(ValueError):
                RadarEngine.from_config_file(bad)
            with self.assertRaises(ValueError):
                RadarEngine.from_config_file(Path(tmp) / "missing.json")
            good = Path(tmp) / "good.json"
            good.write_text(json.dumps({"radar_radius_m": 5000}))
            self.assertEqual(
                RadarEngine.from_config_file(good).radar_radius_m, 5000)

    def test_engine_survives_bad_calls_and_keeps_working(self):
        self.engine.spawn("drone", 3000, 0, vx_mps=-20)
        for call in (lambda: self.engine.spawn("drone", math.nan, 0),
                     lambda: self.engine.tick(-5),
                     lambda: self.engine.detect_step(None, None)):
            with self.assertRaises(ValueError):
                call()
        alerts = self.engine.tick(10)
        self.assertIsInstance(alerts, list)
        self.assertEqual(len(self.engine.detected_tracks()), 1)


if __name__ == "__main__":
    unittest.main()
