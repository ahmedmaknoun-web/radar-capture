import unittest

from radar_capture.engine import RadarEngine
from radar_capture.models import Track


class RadarEngineTests(unittest.TestCase):
    def setUp(self):
        self.engine = RadarEngine()

    def test_exact_4km_boundary(self):
        self.assertEqual(self.engine.radar_radius_m, 4000)
        inside = self.engine.spawn("drone", 4000, 0)
        outside = self.engine.spawn("drone", 4000.01, 0)
        detected = {track.track_id for track in self.engine.detected_tracks()}
        self.assertIn(inside.track_id, detected)
        self.assertNotIn(outside.track_id, detected)

    def test_alert_zones(self):
        self.assertEqual(self.engine.alert_level_for_distance(4000), "detected")
        self.assertEqual(self.engine.alert_level_for_distance(2000), "warning")
        self.assertEqual(self.engine.alert_level_for_distance(500), "critical")
        self.assertIsNone(self.engine.alert_level_for_distance(4001))

    def test_friend_blue_unknown_red(self):
        friend = self.engine.spawn(
            "person", 100, 0, shoe_tag_id="SHOE-FRIEND-001"
        )
        unknown = self.engine.spawn("person", -100, 0)
        self.assertEqual(friend.to_dict(self.engine.classify(friend.shoe_tag_id))["color"], "blue")
        self.assertEqual(unknown.to_dict(self.engine.classify(unknown.shoe_tag_id))["color"], "red")

    def test_floor_tile_coordinates_and_classification(self):
        friend_step = self.engine.detect_step(
            -0.75, 0.25, pressure=0.9, shoe_tag_id="SHOE-FRIEND-001"
        )
        unknown_step = self.engine.detect_step(1.25, -0.75, pressure=0.9)
        self.assertIsNotNone(friend_step)
        self.assertEqual(friend_step.color, "blue")
        self.assertEqual((friend_step.x_m, friend_step.y_m), (-0.75, 0.25))
        self.assertIsNotNone(unknown_step)
        self.assertEqual(unknown_step.color, "red")
        self.assertEqual((unknown_step.x_m, unknown_step.y_m), (1.25, -0.75))

    def test_low_pressure_is_noise(self):
        self.assertIsNone(self.engine.detect_step(0, 0, pressure=0.1))

    def test_track_moves_and_crosses_warning_zone(self):
        track = self.engine.spawn("car", 2100, 0, vx_mps=-100)
        alerts = self.engine.tick(1)
        self.assertEqual(track.distance_m, 2000)
        self.assertEqual([alert.level for alert in alerts], ["warning"])

    def test_spawn_skips_manually_taken_ids(self):
        # Regression: spawn() used to generate PERSON-001 even when that id
        # was already added manually, then fail on its own duplicate.
        self.engine.add_track(Track("PERSON-001", "person", 10, 0))
        spawned = self.engine.spawn("person", 20, 0)
        self.assertNotEqual(spawned.track_id, "PERSON-001")
        self.assertIn(spawned.track_id, self.engine.tracks)

    def test_demo_contains_all_target_types(self):
        self.engine.load_demo_scenario()
        kinds = {track.kind for track in self.engine.detected_tracks()}
        self.assertEqual(kinds, {"plane", "drone", "car", "person"})
        self.assertGreaterEqual(len(self.engine.step_events), 2)


if __name__ == "__main__":
    unittest.main()
