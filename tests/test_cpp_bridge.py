import shutil
import unittest
from pathlib import Path

from radar_capture.cpp_bridge import CppTracker, find_binary
from radar_capture.demo import run_cpp_demo

CONFIG = Path(__file__).resolve().parents[1] / "config.json"


@unittest.skipUnless(
    find_binary() or shutil.which("g++") or shutil.which("clang++"),
    "C++ core binary/compiler unavailable",
)
class CppBridgeTests(unittest.TestCase):
    def test_blue_red_zones_and_floor(self):
        with CppTracker(["SHOE-FRIEND-001"]) as tracker:
            step = tracker.detect_step(-0.75, 0.25, 0.9, "SHOE-FRIEND-001")
            self.assertEqual(step["color"], "blue")
            self.assertEqual((step["x_m"], step["y_m"]), (-0.75, 0.25))
            self.assertIsNone(tracker.detect_step(0, 0, 0.1))
            result = tracker.update(
                0.0,
                [
                    {"kind": "person", "x_m": 100, "y_m": 0,
                     "shoe_tag_id": "SHOE-FRIEND-001"},
                    {"kind": "drone", "x_m": 3900, "y_m": 0, "altitude_m": 90},
                    {"kind": "drone", "x_m": 4000.01, "y_m": 500},
                ],
            )
        tracks = result["tracks"]
        self.assertEqual(len(tracks), 2)  # outside 4 km excluded
        by_kind = {t["kind"]: t for t in tracks}
        self.assertEqual(by_kind["person"]["color"], "blue")
        self.assertEqual(by_kind["person"]["zone"], "critical")
        self.assertEqual(by_kind["drone"]["color"], "red")
        self.assertEqual(by_kind["drone"]["zone"], "detected")
        levels = {a["level"] for a in result["alerts"]}
        self.assertIn("floor_step", levels)

    def test_kalman_velocity_and_identity(self):
        with CppTracker() as tracker:
            result = {}
            for i in range(20):
                result = tracker.update(
                    1.0, [{"kind": "car", "x_m": 3000 - 20 * i, "y_m": 0}]
                )
        self.assertEqual(result["total_tracks"], 1)
        track = result["tracks"][0]
        self.assertAlmostEqual(track["vx_mps"], -20.0, delta=2.0)
        self.assertTrue(track["confirmed"])

    def test_friend_requires_fresh_person_tag(self):
        with CppTracker(["SHOE-FRIEND-001"]) as tracker:
            r = tracker.update(0, [{"kind": "person", "x_m": 100, "y_m": 0,
                                    "shoe_tag_id": "SHOE-FRIEND-001"}])
            self.assertEqual(r["tracks"][0]["color"], "blue")
            r = tracker.update(1, [{"kind": "person", "x_m": 101, "y_m": 0}])
            self.assertEqual(r["tracks"][0]["color"], "red")
            r = tracker.update(1, [{"kind": "plane", "x_m": 1000, "y_m": 0,
                                    "shoe_tag_id": "SHOE-FRIEND-001"}])
            plane = [t for t in r["tracks"] if t["kind"] == "plane"][0]
            self.assertEqual(plane["color"], "red")

    def test_fast_plane_and_input_validation(self):
        with CppTracker() as tracker:
            for i in range(4):
                r = tracker.update(
                    1, [{"kind": "plane", "x_m": 3000 - 260 * i, "y_m": 0}])
            self.assertEqual(r["total_tracks"], 1)
            with self.assertRaises(ValueError):
                tracker.update(1, [{"kind": "drone", "x_m": float("nan"),
                                    "y_m": 0}])
            with self.assertRaises(ValueError):
                tracker.update(-1, [])

    def test_custom_config_reaches_core(self):
        cfg = {"radar_radius_m": 1000, "warning_radius_m": 600,
               "critical_radius_m": 100,
               "floor": {"columns": 2, "rows": 2, "tile_size_m": 0.5,
                         "origin_x_m": -0.5, "origin_y_m": -0.5,
                         "pressure_threshold": 0.99}}
        with CppTracker([], config=cfg) as tracker:
            self.assertIsNone(tracker.detect_step(0, 0, 0.9))
            r = tracker.update(0, [{"kind": "drone", "x_m": 3900, "y_m": 0}])
            self.assertEqual(r["tracks"], [])

    def test_cpp_demo_scenario(self):
        snapshot = run_cpp_demo(CONFIG)
        self.assertEqual(snapshot["engine"], "cpp17-kalman")
        kinds = {t["kind"] for t in snapshot["tracks"]}
        self.assertEqual(kinds, {"plane", "drone", "car", "person"})
        self.assertEqual(snapshot["counts"]["floor_steps"], 2)
        self.assertEqual(snapshot["counts"]["friend"], 1)


if __name__ == "__main__":
    unittest.main()
