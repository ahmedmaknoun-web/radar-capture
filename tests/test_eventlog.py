import json
import tempfile
import unittest
from pathlib import Path

from radar_capture.eventlog import EventLog


class EventLogTests(unittest.TestCase):
    def test_persistence_across_reopen(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "logs" / "events.jsonl"
            log = EventLog(path)
            log.record("warning", "zone", "drone in warning zone",
                       sim_time_s=12.0, track_id="DRONE-001", kind="drone",
                       distance_m=1988.0)
            log.record("info", "system", "started")
            reopened = EventLog(path)
            events = reopened.query()
            self.assertEqual(len(events), 2)
            self.assertEqual(events[0]["track_id"], "DRONE-001")
            # sequence continues, does not restart at 1
            self.assertEqual(reopened.record("info", "system", "again")["seq"], 3)
            # file is valid JSONL
            lines = path.read_text().strip().splitlines()
            self.assertEqual(len(lines), 3)
            for line in lines:
                json.loads(line)

    def test_corrupt_lines_are_skipped_not_fatal(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "events.jsonl"
            path.write_text(
                '{"seq": 1, "message": "ok", "level": "info"}\n'
                "this is not json\n"
                '{"no_message": true}\n'
                '{"seq": 5, "message": "also ok", "level": "warning"}\n')
            log = EventLog(path)
            self.assertEqual(len(log), 2)
            self.assertEqual(log.corrupt_lines, 2)
            self.assertEqual(log.record("info", "system", "next")["seq"], 6)

    def test_filters_and_export(self):
        log = EventLog()
        log.record("warning", "zone", "Unknown drone near", track_id="D1")
        log.record("critical", "zone", "Unknown plane close", track_id="P1")
        log.record("floor_step", "floor", "Friend footstep on TILE-R04-C06")
        self.assertEqual(len(log.query(level="warning")), 1)
        self.assertEqual(len(log.query(category="floor")), 1)
        self.assertEqual(len(log.query(track_id="P1")), 1)
        self.assertEqual(len(log.query(text="unknown")), 2)
        self.assertEqual(len(log.query(limit=2)), 2)
        with self.assertRaises(ValueError):
            log.query(level="bogus")
        exported = json.loads(log.export_json(log.query(level="critical")))
        self.assertEqual(exported[0]["track_id"], "P1")
        csv_text = log.export_csv()
        self.assertIn("seq,timestamp", csv_text)
        self.assertIn("Friend footstep", csv_text)

    def test_unknown_level_category_coerced_not_raised(self):
        log = EventLog()
        event = log.record("nonsense", "nonsense", "still logged")
        self.assertEqual(event["level"], "info")
        self.assertEqual(event["category"], "system")

    def test_record_alert_maps_categories(self):
        log = EventLog()
        log.record_alert({"level": "floor_step", "message": "step",
                          "kind": "person"})
        log.record_alert({"level": "critical", "message": "jam",
                          "kind": "rf_jamming"})
        categories = [e["category"] for e in log.query()]
        self.assertEqual(categories, ["floor", "jamming"])

    def test_memory_limit(self):
        log = EventLog(memory_limit=5)
        for i in range(20):
            log.record("info", "system", f"event {i}")
        self.assertEqual(len(log), 5)
        self.assertEqual(log.query()[-1]["message"], "event 19")


if __name__ == "__main__":
    unittest.main()
