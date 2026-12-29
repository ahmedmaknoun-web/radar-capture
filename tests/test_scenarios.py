import unittest

from radar_capture.eventlog import EventLog
from radar_capture.scenarios import (
    SCENARIOS, SimulationRunner, get_scenario, list_scenarios,
)


class ScenarioTests(unittest.TestCase):
    def test_six_scenarios_listed(self):
        names = [s["name"] for s in list_scenarios()]
        self.assertEqual(len(names), 6)
        self.assertIn("perimeter_watch", names)
        self.assertIn("rf_jamming_incident", names)

    def test_unknown_scenario_rejected(self):
        with self.assertRaises(ValueError):
            get_scenario("nope")
        with self.assertRaises(ValueError):
            SimulationRunner(scenario_name="nope")

    def test_every_scenario_runs_without_crashing(self):
        for name in SCENARIOS:
            with self.subTest(scenario=name):
                runner = SimulationRunner(event_log=EventLog(),
                                          scenario_name=name)
                snap = None
                for _ in range(45):
                    snap = runner.tick(1.0)
                self.assertEqual(snap["sim_time_s"], 45.0)
                self.assertGreater(len(snap["tracks"]), 0)
                self.assertIn(snap["jamming"]["assessment"]["level"],
                              ("none", "suspected", "confirmed"))
                self.assertGreater(len(snap["events"]), 0)

    def test_perimeter_watch_shapes_and_zones(self):
        runner = SimulationRunner(event_log=EventLog())
        for _ in range(34):
            snap = runner.tick(1.0)
        by_kind = {}
        for track in snap["tracks"]:
            by_kind.setdefault(track["kind"], []).append(track)
        self.assertEqual(by_kind["plane"][0]["shape"], "triangle")
        self.assertEqual(by_kind["drone"][0]["shape"], "cube")
        self.assertTrue(all(t["color"] == "orange" for t in by_kind["car"]))
        persons = {t["classification"]: t for t in by_kind["person"]}
        self.assertEqual(persons["friend"]["color"], "blue")
        self.assertEqual(persons["unknown"]["color"], "red")
        self.assertEqual(snap["zones_m"],
                         {"detected": 4000.0, "warning": 2000.0,
                          "critical": 500.0})
        # simulated interference (on at T+10) is confirmed by T+34
        self.assertEqual(snap["jamming"]["assessment"]["level"], "confirmed")
        bearing = snap["jamming"]["assessment"]["bearing_deg"]
        self.assertIsNotNone(bearing)
        self.assertTrue(45 < bearing < 135)  # source is east of the site

    def test_deterministic_replay(self):
        def run():
            runner = SimulationRunner(event_log=EventLog())
            for _ in range(30):
                snap = runner.tick(1.0)
            return [(t["track_id"], t["x_m"], t["y_m"]) for t in snap["tracks"]]
        self.assertEqual(run(), run())

    def test_manual_controls_and_logging(self):
        log = EventLog()
        runner = SimulationRunner(event_log=log)
        track = runner.manual_spawn("drone")
        self.assertEqual(track["kind"], "drone")
        friend = runner.manual_friend()
        self.assertEqual(friend["color"], "blue")
        step = runner.manual_step(0.25, 0.25, 0.9, "SHOE-FRIEND-001")
        self.assertEqual(step["color"], "blue")
        self.assertIsNone(runner.manual_step(0.25, 0.25, 0.01))  # too light
        state = runner.manual_jammer(True)
        self.assertTrue(state["simulated_source_enabled"])
        with self.assertRaises(ValueError):
            runner.manual_spawn("submarine")
        with self.assertRaises(ValueError):
            runner.manual_jammer(True, power_dbm=float("nan"))
        categories = {e["category"] for e in log.query(limit=500)}
        self.assertIn("control", categories)

    def test_reset_restores_start(self):
        runner = SimulationRunner(event_log=EventLog())
        for _ in range(20):
            runner.tick(1.0)
        runner.reset()
        self.assertEqual(runner.sim_time_s, 0.0)
        snap = runner.tick(1.0)
        self.assertEqual(snap["sim_time_s"], 1.0)

    def test_bad_dt_rejected(self):
        runner = SimulationRunner(event_log=EventLog())
        for bad in (-1, float("nan"), float("inf"), "fast", None, True):
            with self.assertRaises(ValueError):
                runner.tick(bad)


if __name__ == "__main__":
    unittest.main()
