import json
import threading
import unittest
import urllib.error
import urllib.request

from radar_capture.eventlog import EventLog
from radar_capture.server import create_server


class ServerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server, cls.service = create_server(
            "127.0.0.1", 0, event_log=EventLog())
        cls.port = cls.server.server_address[1]
        cls.thread = threading.Thread(target=cls.server.serve_forever,
                                      daemon=True)
        cls.thread.start()
        # pause so state is deterministic during tests
        cls.post("/api/control", {"action": "pause"})

    @classmethod
    def tearDownClass(cls):
        cls.service.stop()
        cls.server.shutdown()
        cls.server.server_close()

    @classmethod
    def get(cls, path):
        with urllib.request.urlopen(
                f"http://127.0.0.1:{cls.port}{path}", timeout=5) as res:
            return res.status, res.headers.get_content_type(), res.read()

    @classmethod
    def post(cls, path, payload, raw=None):
        data = raw if raw is not None else json.dumps(payload).encode()
        req = urllib.request.Request(
            f"http://127.0.0.1:{cls.port}{path}", data=data,
            headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=5) as res:
                return res.status, json.loads(res.read())
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read())

    def test_gui_and_static_files_served(self):
        status, ctype, body = self.get("/")
        self.assertEqual(status, 200)
        self.assertIn(b"Radar Capture", body)
        self.assertIn(b'id="radar"', body)
        for path in ("/app.js", "/style.css"):
            status, _, body = self.get(path)
            self.assertEqual(status, 200)
            self.assertGreater(len(body), 500)

    def test_state_shape(self):
        _, _, body = self.get("/api/state")
        state = json.loads(body)
        for key in ("tracks", "tiles", "recent_steps", "events", "jamming",
                    "scenario", "zones_m", "playing", "speed", "sim_time_s"):
            self.assertIn(key, state)
        self.assertEqual(state["zones_m"]["detected"], 4000.0)
        self.assertEqual(len(state["tiles"]), 96)

    def test_scenarios_and_switch(self):
        _, _, body = self.get("/api/scenarios")
        self.assertEqual(len(json.loads(body)["scenarios"]), 6)
        status, data = self.post("/api/scenario",
                                 {"name": "rf_jamming_incident"})
        self.assertEqual(status, 200)
        status, data = self.post("/api/scenario", {"name": "bogus"})
        self.assertEqual(status, 400)
        self.assertIn("error", data)
        self.post("/api/scenario", {"name": "perimeter_watch"})

    def test_control_play_pause_speed_step(self):
        status, data = self.post("/api/control",
                                 {"action": "speed", "speed": 4})
        self.assertEqual((status, data["speed"]), (200, 4.0))
        status, _ = self.post("/api/control", {"action": "speed", "speed": 3})
        self.assertEqual(status, 400)
        _, before = self.post("/api/control", {"action": "pause"})
        _, after = self.post("/api/control", {"action": "step", "seconds": 2})
        self.assertAlmostEqual(after["sim_time_s"] - before["sim_time_s"], 2.0)
        status, _ = self.post("/api/control", {"action": "explode"})
        self.assertEqual(status, 400)
        self.post("/api/control", {"action": "speed", "speed": 1})

    def test_spawn_step_jamming_endpoints(self):
        status, data = self.post("/api/spawn", {"kind": "drone"})
        self.assertEqual(status, 201)
        self.assertEqual(data["track"]["shape"], "cube")
        status, data = self.post("/api/spawn", {"kind": "friend"})
        self.assertEqual(data["track"]["color"], "blue")
        status, _ = self.post("/api/spawn", {"kind": "submarine"})
        self.assertEqual(status, 400)
        status, data = self.post("/api/step", {
            "x_m": 0.25, "y_m": 0.25, "pressure": 0.9,
            "shoe_tag_id": "SHOE-FRIEND-001"})
        self.assertEqual(data["step"]["color"], "blue")
        status, data = self.post("/api/jamming", {"enabled": True})
        self.assertTrue(data["jamming"]["simulated_source_enabled"])
        status, _ = self.post("/api/jamming", {"enabled": "yes"})
        self.assertEqual(status, 400)
        self.post("/api/jamming", {"enabled": False})

    def test_events_filter_and_export(self):
        self.post("/api/tick", {"seconds": 5})
        _, _, body = self.get("/api/events?level=warning&limit=50")
        events = json.loads(body)["events"]
        self.assertTrue(all(e["level"] == "warning" for e in events))
        _, ctype, body = self.get("/api/events/export?format=csv")
        self.assertEqual(ctype, "text/csv")
        self.assertIn(b"seq,timestamp", body)
        _, _, body = self.get("/api/events/export?format=json")
        self.assertIsInstance(json.loads(body), list)
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self.get("/api/events/export?format=xml")
        self.assertEqual(ctx.exception.code, 400)
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self.get("/api/events?level=bogus")
        self.assertEqual(ctx.exception.code, 400)

    def test_bad_requests_never_crash_server(self):
        status, data = self.post("/api/control", None, raw=b"{not json")
        self.assertEqual(status, 400)
        status, data = self.post("/api/control", None, raw=b"[1,2,3]")
        self.assertEqual(status, 400)
        status, data = self.post("/api/step", {"x_m": "east", "y_m": 0})
        self.assertEqual(status, 400)
        status, data = self.post("/api/nope", {})
        self.assertEqual(status, 404)
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self.get("/nope")
        self.assertEqual(ctx.exception.code, 404)
        # still alive and well
        status, _, body = self.get("/api/health")
        self.assertEqual(json.loads(body)["status"], "ok")


if __name__ == "__main__":
    unittest.main()
