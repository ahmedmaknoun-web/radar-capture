import json
import math
import unittest
from dataclasses import FrozenInstanceError

from radar_capture.jamming import (
    JammingDetector,
    RfObservation,
    RfSensorNode,
    simulate_jammer,
)
from radar_capture.models import Alert


def ring_nodes(count=8, radius_m=500.0):
    return [
        RfSensorNode(
            node_id=f"RF-{i:02d}",
            x_m=radius_m * math.sin(2 * math.pi * i / count),
            y_m=radius_m * math.cos(2 * math.pi * i / count),
        )
        for i in range(count)
    ]


def observation(node_id, timestamp=0.0, **overrides):
    """A quiet observation unless overridden."""
    fields = dict(
        node_id=node_id,
        noise_floor_dbm=-95.0,
        baseline_dbm=-95.0,
        gps_cn0_dbhz=42.0,
        gps_satellites=10,
        link_packet_loss=0.0,
        link_rssi_dbm=-65.0,
        timestamp=timestamp,
    )
    fields.update(overrides)
    return RfObservation(**fields)


def frame(nodes, timestamp=0.0, **overrides):
    return [observation(node.node_id, timestamp, **overrides) for node in nodes]


# Strong interference on every signal.
STRONG = dict(
    noise_floor_dbm=-70.0,          # 25 dB rise
    gps_cn0_dbhz=20.0,
    gps_satellites=2,
    link_packet_loss=0.6,
    link_rssi_dbm=-95.0,
)
# Moderate interference: raw level "suspected".
SUSPECTED = dict(
    noise_floor_dbm=-83.0,          # 12 dB rise
    gps_cn0_dbhz=33.0,
    gps_satellites=7,
    link_packet_loss=0.15,
    link_rssi_dbm=None,
)
# Raw "none" but inside the hysteresis band below the suspected threshold.
BORDERLINE_LOW = dict(
    noise_floor_dbm=-85.0,          # 10 dB rise
    gps_cn0_dbhz=35.0,
    gps_satellites=8,
    link_packet_loss=0.1,
    link_rssi_dbm=None,
)
# Raw "suspected" but inside the hysteresis band below confirmed.
BORDERLINE_HIGH = dict(
    noise_floor_dbm=-81.0,          # 14 dB rise
    gps_cn0_dbhz=30.0,
    gps_satellites=6,
    link_packet_loss=0.25,
    link_rssi_dbm=None,
)


class ModelValidationTests(unittest.TestCase):
    def test_node_and_observation_basics(self):
        node = RfSensorNode("RF-1", 100, -50)
        self.assertEqual((node.x_m, node.y_m), (100.0, -50.0))
        obs = observation("RF-1", noise_floor_dbm=-80.0)
        self.assertEqual(obs.noise_rise_db, 15.0)
        with self.assertRaises(FrozenInstanceError):
            node.x_m = 0.0

    def test_node_validation(self):
        for kwargs in (
            dict(node_id="", x_m=0, y_m=0),
            dict(node_id="  ", x_m=0, y_m=0),
            dict(node_id="RF-1", x_m=math.nan, y_m=0),
            dict(node_id="RF-1", x_m=0, y_m=math.inf),
            dict(node_id="RF-1", x_m=True, y_m=0),
        ):
            with self.assertRaises(ValueError, msg=str(kwargs)):
                RfSensorNode(**kwargs)

    def test_observation_validation(self):
        bad = (
            dict(link_packet_loss=1.5),
            dict(link_packet_loss=-0.1),
            dict(link_packet_loss=math.nan),
            dict(gps_cn0_dbhz=100.0),
            dict(gps_cn0_dbhz=-1.0),
            dict(gps_satellites=-1),
            dict(gps_satellites=2.5),
            dict(gps_satellites=True),
            dict(noise_floor_dbm=math.inf),
            dict(baseline_dbm=-500.0),
            dict(link_rssi_dbm=100.0),
            dict(timestamp=-1.0),
        )
        for overrides in bad:
            with self.assertRaises(ValueError, msg=str(overrides)):
                observation("RF-1", **overrides)

    def test_detector_config_validation(self):
        nodes = ring_nodes(4)
        bad_kwargs = (
            dict(suspected_threshold=0.7, confirmed_threshold=0.65),
            dict(suspected_threshold=0.0),
            dict(confirmed_threshold=1.5),
            dict(raise_frames=0),
            dict(clear_frames=-1),
            dict(raise_frames=1.5),
            dict(hysteresis_margin=0.35),
            dict(hysteresis_margin=-0.1),
            dict(spectrum_weight=-1.0),
            dict(spectrum_weight=0.0, gps_weight=0.0, link_weight=0.0),
            dict(noise_rise_deadband_db=20.0, noise_rise_full_scale_db=20.0),
            dict(expected_gps_satellites=0),
            dict(confirmed_min_noise_score=-0.1),
            dict(confirmed_min_noise_score=1.5),
        )
        for kwargs in bad_kwargs:
            with self.assertRaises(ValueError, msg=str(kwargs)):
                JammingDetector(nodes, **kwargs)
        with self.assertRaises(ValueError):
            JammingDetector([nodes[0], nodes[0]])
        with self.assertRaises(ValueError):
            JammingDetector(["not-a-node"])


class ScoringTests(unittest.TestCase):
    def setUp(self):
        self.nodes = ring_nodes()
        self.detector = JammingDetector(self.nodes, raise_frames=1)

    def test_quiet_frame_scores_zero(self):
        result = self.detector.update(frame(self.nodes))
        self.assertEqual(result.score, 0.0)
        self.assertEqual(result.raw_level, "none")
        self.assertEqual(result.level, "none")
        self.assertIsNone(result.bearing_deg)
        self.assertEqual(result.alerts, ())

    def test_strong_frame_confirms(self):
        result = self.detector.update(frame(self.nodes, **STRONG))
        self.assertGreater(result.score, 0.9)
        self.assertEqual(result.raw_level, "confirmed")
        self.assertEqual(result.level, "confirmed")
        self.assertEqual(result.max_noise_rise_db, 25.0)
        self.assertEqual(result.node_count, len(self.nodes))

    def test_suspected_frame(self):
        result = self.detector.update(frame(self.nodes, **SUSPECTED))
        self.assertEqual(result.raw_level, "suspected")
        self.assertGreaterEqual(result.score, 0.35)
        self.assertLess(result.score, 0.65)

    def test_deadband_ignores_small_rise(self):
        result = self.detector.update(
            frame(self.nodes, noise_floor_dbm=-93.0)  # 2 dB rise
        )
        self.assertEqual(result.spectrum_score, 0.0)
        self.assertEqual(result.score, 0.0)

    def test_single_signal_alone_does_not_confirm(self):
        # Noise rise only, GPS/link healthy.
        result = self.detector.update(
            frame(self.nodes, noise_floor_dbm=-70.0)
        )
        self.assertEqual(result.spectrum_score, 1.0)
        self.assertEqual(result.raw_level, "suspected")

        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(
            frame(self.nodes, gps_cn0_dbhz=20.0, gps_satellites=2)
        )
        self.assertGreater(result.gps_score, 0.9)
        self.assertEqual(result.raw_level, "none")

        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(
            frame(
                self.nodes,
                link_packet_loss=1.0,
                link_rssi_dbm=-105.0,
            )
        )
        self.assertEqual(result.link_score, 1.0)
        self.assertEqual(result.raw_level, "none")

    def test_zero_noise_rise_cannot_confirm_under_any_weights(self):
        # GPS + link fully collapsed but no spectrum rise, with the
        # spectrum weight removed entirely: the confirmed_min_noise_score
        # gate (ported from C++) caps this at "suspected" however high
        # the fused score goes, even sustained over many frames.
        detector = JammingDetector(
            self.nodes,
            raise_frames=1,
            spectrum_weight=0.0,
            gps_weight=0.5,
            link_weight=0.5,
        )
        for t in range(5):
            result = detector.update(
                frame(
                    self.nodes,
                    t,
                    gps_cn0_dbhz=20.0,
                    gps_satellites=2,
                    link_packet_loss=1.0,
                    link_rssi_dbm=-105.0,
                )
            )
        self.assertEqual(result.spectrum_score, 0.0)
        self.assertGreaterEqual(result.score, 0.65)
        self.assertEqual(result.raw_level, "suspected")
        self.assertEqual(result.level, "suspected")

        # A rise too small to reach the gate also cannot confirm...
        result = detector.update(
            frame(
                self.nodes,
                5,
                noise_floor_dbm=-90.0,  # 5 dB rise: spectrum score < 0.20
                gps_cn0_dbhz=20.0,
                gps_satellites=2,
                link_packet_loss=1.0,
                link_rssi_dbm=-105.0,
            )
        )
        self.assertLess(result.spectrum_score, 0.20)
        self.assertEqual(result.raw_level, "suspected")
        # ...while a real rise past the gate confirms as before.
        result = detector.update(
            frame(
                self.nodes,
                6,
                noise_floor_dbm=-85.0,  # 10 dB rise: spectrum score > 0.20
                gps_cn0_dbhz=20.0,
                gps_satellites=2,
                link_packet_loss=1.0,
                link_rssi_dbm=-105.0,
            )
        )
        self.assertGreaterEqual(result.spectrum_score, 0.20)
        self.assertEqual(result.raw_level, "confirmed")

    def test_missing_gps_renormalises_weights(self):
        result = self.detector.update(
            frame(
                self.nodes,
                noise_floor_dbm=-70.0,
                gps_cn0_dbhz=None,
                gps_satellites=None,
                link_packet_loss=0.6,
                link_rssi_dbm=None,
            )
        )
        self.assertIsNone(result.gps_score)
        self.assertEqual(result.score, 1.0)

    def test_partial_gps_fields(self):
        result = self.detector.update(
            frame(self.nodes, gps_cn0_dbhz=None, gps_satellites=0)
        )
        self.assertEqual(result.gps_score, 1.0)

    def test_score_increases_with_noise_rise(self):
        scores = []
        for rise in (0.0, 5.0, 10.0, 15.0, 25.0):
            detector = JammingDetector(self.nodes, raise_frames=1)
            result = detector.update(
                frame(self.nodes, noise_floor_dbm=-95.0 + rise)
            )
            scores.append(result.score)
        self.assertEqual(scores, sorted(scores))
        self.assertLess(scores[0], scores[-1])

    def test_worst_node_counts_when_others_quiet(self):
        observations = frame(self.nodes)
        observations[0] = observation(self.nodes[0].node_id, **STRONG)
        result = self.detector.update(observations)
        # One bad node out of eight: noticeable, but not confirmed.
        self.assertGreater(result.score, 0.2)
        self.assertLess(result.score, 0.65)

    def test_custom_weights_and_thresholds(self):
        detector = JammingDetector(
            self.nodes,
            raise_frames=1,
            suspected_threshold=0.1,
            confirmed_threshold=0.2,
            spectrum_weight=1.0,
            gps_weight=0.0,
            link_weight=0.0,
        )
        result = detector.update(frame(self.nodes, noise_floor_dbm=-83.0))
        self.assertEqual(result.score, result.spectrum_score)
        self.assertEqual(result.raw_level, "confirmed")


class BearingTests(unittest.TestCase):
    def setUp(self):
        self.nodes = ring_nodes()

    def test_bearing_east_and_northeast_from_simulation(self):
        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(
            simulate_jammer(self.nodes, 3000.0, 0.0, power_dbm=-30.0)
        )
        self.assertAlmostEqual(result.bearing_deg, 90.0, places=6)
        self.assertGreater(result.bearing_confidence, 0.3)
        self.assertGreater(result.weighted_centroid_x_m, 0.0)
        self.assertAlmostEqual(result.weighted_centroid_y_m, 0.0, places=6)

        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(
            simulate_jammer(self.nodes, 2000.0, 2000.0, power_dbm=-30.0)
        )
        self.assertAlmostEqual(result.bearing_deg, 45.0, places=6)

        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(
            simulate_jammer(self.nodes, 0.0, -3000.0, power_dbm=-30.0)
        )
        self.assertAlmostEqual(result.bearing_deg, 180.0, places=6)

    def test_asymmetric_layout_bearing_follows_strongest_rise(self):
        # Regression: a close east node with a strong rise and a far west
        # node with a weaker rise.  The power-weighted position centroid
        # sits far to the west (distance outvotes strength), so a
        # centroid-derived bearing pointed west -- 180 degrees from the
        # strongest node.  Unit-vector voting must point east.
        nodes = [
            RfSensorNode("E-CLOSE", 100.0, 0.0),
            RfSensorNode("W-FAR", -10_000.0, 0.0),
        ]
        detector = JammingDetector(nodes, raise_frames=1)
        result = detector.update(
            [
                observation("E-CLOSE", noise_floor_dbm=-75.0),  # 20 dB rise
                observation("W-FAR", noise_floor_dbm=-85.0),    # 10 dB rise
            ]
        )
        # Centroid fields are kept, and still sit west of the origin...
        self.assertLess(result.weighted_centroid_x_m, 0.0)
        self.assertAlmostEqual(result.weighted_centroid_y_m, 0.0, places=6)
        # ...but the bearing follows the stronger eastern rise.
        self.assertAlmostEqual(result.bearing_deg, 90.0, places=6)
        self.assertGreater(result.bearing_confidence, 0.0)

    def test_weak_rise_bearing_has_low_confidence(self):
        # Same geometry, weak vs strong rise: confidence is strength-gated,
        # so a barely-contributing rise cannot look confident.
        nodes = ring_nodes(4)

        def graded(rises):
            return [
                observation(node.node_id, noise_floor_dbm=-95.0 + rise)
                for node, rise in zip(nodes, rises)
            ]

        weak = JammingDetector(nodes, raise_frames=1).update(
            graded([2.0, 2.0, 2.0, 1.5])  # max rise 2 dB
        )
        strong = JammingDetector(nodes, raise_frames=1).update(
            graded([20.0, 20.0, 20.0, 15.0])
        )
        self.assertIsNotNone(weak.bearing_deg)
        self.assertLess(weak.bearing_confidence, 0.1)
        self.assertLess(
            weak.bearing_confidence, strong.bearing_confidence / 3.0
        )

    def test_single_node_has_no_bearing(self):
        node = RfSensorNode("RF-ONLY", 500.0, 0.0)
        detector = JammingDetector([node], raise_frames=1)
        result = detector.update([observation("RF-ONLY", **STRONG)])
        self.assertEqual(result.raw_level, "confirmed")
        self.assertIsNone(result.bearing_deg)
        self.assertEqual(result.bearing_confidence, 0.0)

    def test_one_contributing_node_has_no_bearing(self):
        observations = frame(self.nodes)
        observations[2] = observation(self.nodes[2].node_id, **STRONG)
        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(observations)
        self.assertIsNone(result.bearing_deg)
        self.assertLess(result.bearing_confidence, 0.2)

    def test_symmetric_equal_rise_has_no_bearing(self):
        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(frame(self.nodes, **STRONG))
        self.assertIsNone(result.bearing_deg)
        self.assertEqual(result.bearing_confidence, 0.0)

    def test_no_registered_nodes_scores_without_bearing(self):
        detector = JammingDetector(raise_frames=1)
        result = detector.update(frame(self.nodes, **STRONG))
        self.assertEqual(result.raw_level, "confirmed")
        self.assertIsNone(result.bearing_deg)

    def test_nodes_can_be_supplied_per_frame(self):
        detector = JammingDetector(raise_frames=1)
        result = detector.update(
            simulate_jammer(self.nodes, 3000.0, 0.0, power_dbm=-30.0),
            nodes=self.nodes,
        )
        self.assertAlmostEqual(result.bearing_deg, 90.0, places=6)

    def test_more_nodes_raise_confidence(self):
        few = ring_nodes(4)
        result_few = JammingDetector(few, raise_frames=1).update(
            simulate_jammer(few, 3000.0, 0.0, power_dbm=-30.0)
        )
        result_many = JammingDetector(self.nodes, raise_frames=1).update(
            simulate_jammer(self.nodes, 3000.0, 0.0, power_dbm=-30.0)
        )
        self.assertGreater(
            result_many.bearing_confidence, result_few.bearing_confidence
        )


class DebounceTests(unittest.TestCase):
    def setUp(self):
        self.nodes = ring_nodes()

    def test_raise_requires_consecutive_frames(self):
        detector = JammingDetector(self.nodes)  # raise_frames=3
        for t in range(2):
            result = detector.update(frame(self.nodes, t, **STRONG))
            self.assertEqual(result.raw_level, "confirmed")
            self.assertEqual(result.level, "none")
            self.assertEqual(result.alerts, ())
        result = detector.update(frame(self.nodes, 2, **STRONG))
        self.assertEqual(result.level, "confirmed")
        self.assertEqual(len(result.alerts), 1)
        # Staying confirmed does not re-alert.
        result = detector.update(frame(self.nodes, 3, **STRONG))
        self.assertEqual(result.level, "confirmed")
        self.assertEqual(result.alerts, ())
        self.assertEqual(len(detector.alerts), 1)

    def test_single_spike_never_raises_and_counter_resets(self):
        detector = JammingDetector(self.nodes)
        sequence = [STRONG, {}, STRONG, STRONG]
        for t, overrides in enumerate(sequence):
            result = detector.update(frame(self.nodes, t, **overrides))
            self.assertEqual(result.level, "none", msg=f"frame {t}")
        result = detector.update(frame(self.nodes, 4, **STRONG))
        self.assertEqual(result.level, "confirmed")

    def test_mixed_levels_raise_to_sustained_level(self):
        detector = JammingDetector(self.nodes)
        detector.update(frame(self.nodes, 0, **SUSPECTED))
        detector.update(frame(self.nodes, 1, **STRONG))
        result = detector.update(frame(self.nodes, 2, **SUSPECTED))
        # Three frames at/above suspected, only one at confirmed.
        self.assertEqual(result.level, "suspected")

    def test_clear_requires_consecutive_clear_frames(self):
        detector = JammingDetector(
            self.nodes, raise_frames=1, clear_frames=3
        )
        detector.update(frame(self.nodes, 0, **STRONG))
        self.assertEqual(detector.level, "confirmed")
        for t in (1, 2):
            result = detector.update(frame(self.nodes, t, **SUSPECTED))
            self.assertEqual(result.level, "confirmed")
        result = detector.update(frame(self.nodes, 3, **SUSPECTED))
        self.assertEqual(result.level, "suspected")
        self.assertEqual(result.alerts[0]["jamming_level"], "suspected")
        for t in (4, 5):
            result = detector.update(frame(self.nodes, t))
            self.assertEqual(result.level, "suspected")
        result = detector.update(frame(self.nodes, 6))
        self.assertEqual(result.level, "none")
        self.assertIn("cleared", result.alerts[0]["message"])

    def test_mixed_clear_window_downgrades_conservatively(self):
        detector = JammingDetector(
            self.nodes, raise_frames=1, clear_frames=3
        )
        detector.update(frame(self.nodes, 0, **STRONG))
        detector.update(frame(self.nodes, 1, **SUSPECTED))
        detector.update(frame(self.nodes, 2))
        result = detector.update(frame(self.nodes, 3))
        # Highest raw level in the clear window was "suspected".
        self.assertEqual(result.level, "suspected")

    def test_hysteresis_band_holds_suspected(self):
        detector = JammingDetector(
            self.nodes, raise_frames=1, clear_frames=2
        )
        detector.update(frame(self.nodes, 0, **SUSPECTED))
        self.assertEqual(detector.level, "suspected")
        for t in range(1, 6):
            result = detector.update(frame(self.nodes, t, **BORDERLINE_LOW))
            self.assertEqual(result.raw_level, "none")
            self.assertGreater(result.score, 0.30)  # inside the band
            self.assertEqual(result.level, "suspected")
        detector.update(frame(self.nodes, 6))
        result = detector.update(frame(self.nodes, 7))
        self.assertEqual(result.level, "none")

    def test_hysteresis_band_holds_confirmed(self):
        detector = JammingDetector(
            self.nodes, raise_frames=1, clear_frames=2
        )
        detector.update(frame(self.nodes, 0, **STRONG))
        for t in range(1, 6):
            result = detector.update(
                frame(self.nodes, t, **BORDERLINE_HIGH)
            )
            self.assertEqual(result.raw_level, "suspected")
            self.assertGreater(result.score, 0.60)  # inside the band
            self.assertLess(result.score, 0.65)
            self.assertEqual(result.level, "confirmed")

    def test_reset(self):
        detector = JammingDetector(self.nodes, raise_frames=1)
        detector.update(frame(self.nodes, 100, **STRONG))
        self.assertEqual(detector.level, "confirmed")
        detector.reset()
        self.assertEqual(detector.level, "none")
        self.assertEqual(detector.alerts, [])
        # Timestamp guard is cleared too.
        result = detector.update(frame(self.nodes, 0))
        self.assertEqual(result.level, "none")


class UpdateValidationTests(unittest.TestCase):
    def setUp(self):
        self.nodes = ring_nodes(4)
        self.detector = JammingDetector(self.nodes)

    def test_empty_and_wrong_type(self):
        with self.assertRaises(ValueError):
            self.detector.update([])
        with self.assertRaises(ValueError):
            self.detector.update([{"node_id": "RF-00"}])

    def test_duplicate_and_unknown_nodes(self):
        obs = observation(self.nodes[0].node_id)
        with self.assertRaises(ValueError):
            self.detector.update([obs, obs])
        with self.assertRaises(ValueError):
            self.detector.update([observation("RF-UNKNOWN")])

    def test_partial_frame_allowed(self):
        result = self.detector.update(frame(self.nodes[:2]))
        self.assertEqual(result.node_count, 2)

    def test_timestamps_must_not_go_backwards(self):
        self.detector.update(frame(self.nodes, 10.0))
        self.detector.update(frame(self.nodes, 10.0))  # equal is fine
        with self.assertRaises(ValueError):
            self.detector.update(frame(self.nodes, 9.0))

    def test_rejected_frame_does_not_advance_timestamp_guard(self):
        # GPS-only weights + a frame with no GPS data is rejected; the
        # corrected retry at an earlier timestamp must still be accepted.
        detector = JammingDetector(
            self.nodes, spectrum_weight=0.0, link_weight=0.0, gps_weight=1.0
        )
        with self.assertRaises(ValueError):
            detector.update(
                frame(
                    self.nodes,
                    100.0,
                    gps_cn0_dbhz=None,
                    gps_satellites=None,
                )
            )
        result = detector.update(frame(self.nodes, 50.0))
        self.assertEqual(result.timestamp, 50.0)


class AlertTests(unittest.TestCase):
    def test_alert_dict_is_engine_compatible(self):
        nodes = ring_nodes()
        detector = JammingDetector(nodes, raise_frames=1)
        result = detector.update(
            simulate_jammer(
                nodes, 1000.0, 0.0, power_dbm=-20.0, timestamp=5.0
            )
        )
        self.assertEqual(result.level, "confirmed")
        self.assertEqual(len(detector.alerts), 1)
        alert = detector.alerts[0]
        # Same keys as models.Alert.to_dict(), plus jamming detail.
        self.assertTrue(set(Alert("warning", "x").to_dict()) <= set(alert))
        self.assertEqual(alert["level"], "critical")
        self.assertEqual(alert["kind"], "rf_jamming")
        self.assertEqual(alert["jamming_level"], "confirmed")
        self.assertEqual(alert["previous_jamming_level"], "none")
        self.assertAlmostEqual(alert["bearing_deg"], 90.0, places=6)
        self.assertEqual(alert["timestamp"], 5.0)
        # No source location is claimed: engine position keys stay None
        # and the node centroid is reported under its own keys instead.
        self.assertIsNone(alert["x_m"])
        self.assertIsNone(alert["y_m"])
        self.assertIsNone(alert["distance_m"])
        self.assertAlmostEqual(
            alert["centroid_x_m"],
            round(result.weighted_centroid_x_m, 2),
            places=6,
        )
        self.assertAlmostEqual(
            alert["centroid_y_m"],
            round(result.weighted_centroid_y_m, 2),
            places=6,
        )
        json.dumps(alert)  # must be JSON-serialisable
        json.dumps(result.to_dict())

    def test_suspected_alert_maps_to_warning(self):
        nodes = ring_nodes()
        detector = JammingDetector(nodes, raise_frames=1)
        detector.update(frame(nodes, **SUSPECTED))
        self.assertEqual(detector.alerts[0]["level"], "warning")


class SimulationTests(unittest.TestCase):
    def setUp(self):
        self.nodes = ring_nodes()

    def test_deterministic_and_order_preserving(self):
        first = simulate_jammer(self.nodes, 1000.0, 500.0, timestamp=3.0)
        second = simulate_jammer(self.nodes, 1000.0, 500.0, timestamp=3.0)
        self.assertEqual(first, second)
        self.assertEqual(
            [obs.node_id for obs in first],
            [node.node_id for node in self.nodes],
        )
        self.assertTrue(all(obs.timestamp == 3.0 for obs in first))

    def test_nearer_node_degrades_more(self):
        near = RfSensorNode("NEAR", 900.0, 0.0)
        far = RfSensorNode("FAR", -2000.0, 0.0)
        near_obs, far_obs = simulate_jammer([near, far], 1000.0, 0.0)
        self.assertGreater(near_obs.noise_rise_db, far_obs.noise_rise_db)
        self.assertLess(near_obs.gps_cn0_dbhz, far_obs.gps_cn0_dbhz)
        self.assertLessEqual(near_obs.gps_satellites, far_obs.gps_satellites)
        self.assertGreater(
            near_obs.link_packet_loss, far_obs.link_packet_loss
        )
        self.assertLess(near_obs.link_rssi_dbm, far_obs.link_rssi_dbm)

    def test_power_and_path_loss_exponent(self):
        node = [RfSensorNode("RF-1", 0.0, 0.0)]
        weak = simulate_jammer(node, 1000.0, 0.0, power_dbm=-60.0)[0]
        strong = simulate_jammer(node, 1000.0, 0.0, power_dbm=-40.0)[0]
        self.assertGreater(strong.noise_rise_db, weak.noise_rise_db)
        steep = simulate_jammer(
            node, 1000.0, 0.0, power_dbm=-40.0, path_loss_exponent=4.0
        )[0]
        self.assertLess(steep.noise_rise_db, strong.noise_rise_db)

    def test_noise_rise_cap(self):
        node = [RfSensorNode("RF-1", 0.0, 0.0)]
        obs = simulate_jammer(
            node, 10.0, 0.0, power_dbm=30.0, max_noise_rise_db=40.0
        )[0]
        self.assertEqual(obs.noise_rise_db, 40.0)
        self.assertGreaterEqual(obs.gps_satellites, 0)
        self.assertLessEqual(obs.link_packet_loss, 1.0)

    def test_far_jammer_is_quiet_near_jammer_confirms(self):
        detector = JammingDetector(self.nodes, raise_frames=1)
        result = detector.update(
            simulate_jammer(self.nodes, 100_000.0, 0.0)
        )
        self.assertEqual(result.raw_level, "none")
        self.assertLess(result.max_noise_rise_db, 1.0)

        detector = JammingDetector(self.nodes)  # default debounce
        for t in range(3):
            result = detector.update(
                simulate_jammer(
                    self.nodes, 800.0, 0.0, power_dbm=-30.0, timestamp=t
                )
            )
        self.assertEqual(result.level, "confirmed")
        self.assertAlmostEqual(result.bearing_deg, 90.0, places=6)

    def test_simulation_extreme_parameters_saturate_not_raise(self):
        # Individually valid extremes must saturate at the observation
        # model's receiver range instead of raising from its validation.
        obs = simulate_jammer(
            self.nodes, 800.0, 0.0, power_dbm=100.0, baseline_dbm=0.0
        )[0]
        self.assertLessEqual(obs.noise_floor_dbm, 30.0)
        obs = simulate_jammer(
            self.nodes,
            100.0,
            0.0,
            power_dbm=-30.0,
            link_rssi_baseline_dbm=-200.0,
        )[0]
        self.assertGreaterEqual(obs.link_rssi_dbm, -200.0)

    def test_simulation_validation(self):
        with self.assertRaises(ValueError):
            simulate_jammer([], 0.0, 0.0)
        with self.assertRaises(ValueError):
            simulate_jammer(self.nodes, math.nan, 0.0)
        with self.assertRaises(ValueError):
            simulate_jammer(self.nodes, 0.0, 0.0, path_loss_exponent=0.1)
        with self.assertRaises(ValueError):
            simulate_jammer(self.nodes, 0.0, 0.0, reference_distance_m=0.0)
        with self.assertRaises(ValueError):
            simulate_jammer([self.nodes[0], self.nodes[0]], 0.0, 0.0)
        with self.assertRaises(ValueError):
            simulate_jammer(self.nodes, 0.0, 0.0, power_dbm=math.inf)


class DemoAndExportTests(unittest.TestCase):
    def test_package_exports_jamming_api(self):
        import radar_capture

        for name in (
            "JammingAssessment",
            "JammingDetector",
            "JammingLevel",
            "RfObservation",
            "RfSensorNode",
            "simulate_jammer",
        ):
            self.assertIn(name, radar_capture.__all__)
            self.assertTrue(hasattr(radar_capture, name), name)

    def test_jamming_demo_debounces_and_points_east(self):
        from radar_capture.demo import run_jamming_demo

        result = run_jamming_demo()
        self.assertEqual(
            [entry["level"] for entry in result["history"]],
            ["none", "none", "none", "confirmed", "confirmed", "confirmed"],
        )
        self.assertEqual(result["history"][-1]["bearing_deg"], 90.0)
        self.assertEqual(len(result["alerts"]), 1)
        self.assertEqual(result["alerts"][0]["level"], "critical")
        json.dumps(result)

    def test_spectrum_only_without_gps_can_confirm(self):
        # Documented caveat: weights renormalise over reported components,
        # so with no GPS data a saturated spectrum score alone confirms.
        nodes = ring_nodes(4)
        detector = JammingDetector(nodes, raise_frames=1)
        result = detector.update(
            frame(
                nodes,
                noise_floor_dbm=-70.0,
                gps_cn0_dbhz=None,
                gps_satellites=None,
            )
        )
        self.assertEqual(result.raw_level, "confirmed")


if __name__ == "__main__":
    unittest.main()
