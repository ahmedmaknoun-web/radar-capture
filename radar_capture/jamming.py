"""Defensive RF jamming *detection* for the Radar Capture prototype.

This module is receive-only.  It analyses observations reported by passive
sensor nodes (spectrum noise floor, GPS carrier-to-noise density, satellite
count, and link quality) and decides whether those observations are
consistent with radio-frequency interference / jamming nearby.  It never
transmits, jams, or targets anything; the simulation helper only fabricates
the observations a passive receiver *would* report, so the detector can be
exercised without hardware.

Coordinate convention matches :mod:`radar_capture.models`: local metres,
the protected site is at (0, 0), positive x is east, positive y is north,
and bearings are compass degrees (0 = north, 90 = east).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, degrees, hypot, isfinite, log10, sqrt
from typing import Iterable, Literal

JammingLevel = Literal["none", "suspected", "confirmed"]

_LEVEL_ORDER: dict[str, int] = {"none": 0, "suspected": 1, "confirmed": 2}
# Map onto the Alert levels already used by radar_capture.models so the
# alert dicts produced here can sit next to engine alerts unchanged.
_ALERT_LEVEL: dict[str, str] = {
    "none": "detected",
    "suspected": "warning",
    "confirmed": "critical",
}


# --------------------------------------------------------------------------
# Validation helpers
# --------------------------------------------------------------------------

def _finite_float(name: str, value: float, lo: float, hi: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number, got {type(value).__name__}")
    result = float(value)
    if not isfinite(result):
        raise ValueError(f"{name} must be finite, got {value!r}")
    if not lo <= result <= hi:
        raise ValueError(f"{name} must be within [{lo}, {hi}], got {result}")
    return result


def _bounded_int(name: str, value: int, lo: int, hi: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an int, got {type(value).__name__}")
    if not lo <= value <= hi:
        raise ValueError(f"{name} must be within [{lo}, {hi}], got {value}")
    return value


def _node_id(value: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError("node_id must be a non-empty string")
    return value


def _clamp01(value: float) -> float:
    return min(1.0, max(0.0, value))


def _ramp(value: float, start: float, full: float) -> float:
    """0 at/below ``start``, 1 at/above ``full``, linear in between."""
    return _clamp01((value - start) / (full - start))


# --------------------------------------------------------------------------
# Data model
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class RfSensorNode:
    """A passive RF sensor node at a fixed local position (metres)."""

    node_id: str
    x_m: float
    y_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "node_id", _node_id(self.node_id))
        object.__setattr__(
            self, "x_m", _finite_float("x_m", self.x_m, -1e7, 1e7)
        )
        object.__setattr__(
            self, "y_m", _finite_float("y_m", self.y_m, -1e7, 1e7)
        )


@dataclass(frozen=True)
class RfObservation:
    """One passive observation frame reported by a single sensor node.

    ``noise_floor_dbm`` is the measured spectrum noise floor and
    ``baseline_dbm`` the node's quiet baseline; their difference (the noise
    rise) is the primary jamming indicator.  GPS and link fields describe
    collateral degradation.  ``timestamp`` is seconds on any monotonic
    clock (simulation time or epoch); frames fed to one detector must not
    go backwards.
    """

    node_id: str
    noise_floor_dbm: float
    baseline_dbm: float
    gps_cn0_dbhz: float | None = None
    gps_satellites: int | None = None
    link_packet_loss: float = 0.0
    link_rssi_dbm: float | None = None
    timestamp: float = 0.0

    def __post_init__(self) -> None:
        object.__setattr__(self, "node_id", _node_id(self.node_id))
        object.__setattr__(
            self,
            "noise_floor_dbm",
            _finite_float("noise_floor_dbm", self.noise_floor_dbm, -200.0, 30.0),
        )
        object.__setattr__(
            self,
            "baseline_dbm",
            _finite_float("baseline_dbm", self.baseline_dbm, -200.0, 30.0),
        )
        if self.gps_cn0_dbhz is not None:
            object.__setattr__(
                self,
                "gps_cn0_dbhz",
                _finite_float("gps_cn0_dbhz", self.gps_cn0_dbhz, 0.0, 70.0),
            )
        if self.gps_satellites is not None:
            object.__setattr__(
                self,
                "gps_satellites",
                _bounded_int("gps_satellites", self.gps_satellites, 0, 64),
            )
        object.__setattr__(
            self,
            "link_packet_loss",
            _finite_float("link_packet_loss", self.link_packet_loss, 0.0, 1.0),
        )
        if self.link_rssi_dbm is not None:
            object.__setattr__(
                self,
                "link_rssi_dbm",
                _finite_float("link_rssi_dbm", self.link_rssi_dbm, -200.0, 30.0),
            )
        object.__setattr__(
            self,
            "timestamp",
            _finite_float("timestamp", self.timestamp, 0.0, 1e12),
        )

    @property
    def noise_rise_db(self) -> float:
        """Noise floor above the quiet baseline, in dB (may be negative)."""
        return self.noise_floor_dbm - self.baseline_dbm


@dataclass(frozen=True)
class JammingAssessment:
    """Result of feeding one frame of observations to the detector.

    ``level`` is the debounced (stable) level after hysteresis;
    ``raw_level`` is what this single frame's ``score`` alone implies.
    ``alerts`` holds the alert dicts emitted by this frame (usually empty;
    one entry when the stable level changes).  The weighted centroid is a
    diagnostic summary of where the affected *nodes* sit; it is not an
    estimated source location and is not what the bearing is derived from.
    """

    level: JammingLevel
    raw_level: JammingLevel
    score: float
    spectrum_score: float
    gps_score: float | None
    link_score: float
    bearing_deg: float | None
    bearing_confidence: float
    timestamp: float
    node_count: int
    max_noise_rise_db: float
    mean_noise_rise_db: float
    weighted_centroid_x_m: float | None = None
    weighted_centroid_y_m: float | None = None
    alerts: tuple[dict, ...] = field(default=(), compare=False)

    def to_dict(self) -> dict:
        return {
            "level": self.level,
            "raw_level": self.raw_level,
            "score": round(self.score, 4),
            "spectrum_score": round(self.spectrum_score, 4),
            "gps_score": (
                None if self.gps_score is None else round(self.gps_score, 4)
            ),
            "link_score": round(self.link_score, 4),
            "bearing_deg": (
                None if self.bearing_deg is None else round(self.bearing_deg, 2)
            ),
            "bearing_confidence": round(self.bearing_confidence, 4),
            "timestamp": self.timestamp,
            "node_count": self.node_count,
            "max_noise_rise_db": round(self.max_noise_rise_db, 2),
            "mean_noise_rise_db": round(self.mean_noise_rise_db, 2),
            "weighted_centroid_x_m": (
                None
                if self.weighted_centroid_x_m is None
                else round(self.weighted_centroid_x_m, 2)
            ),
            "weighted_centroid_y_m": (
                None
                if self.weighted_centroid_y_m is None
                else round(self.weighted_centroid_y_m, 2)
            ),
            "alerts": [dict(alert) for alert in self.alerts],
        }


# --------------------------------------------------------------------------
# Detector
# --------------------------------------------------------------------------

class JammingDetector:
    """Fuse passive RF observations into a jamming level with debounce.

    Scoring (per frame, each component in 0..1):

    * spectrum -- noise rise above baseline; a small deadband ignores
      ordinary fluctuation, ``noise_rise_full_scale_db`` saturates.
    * GPS -- C/N0 drop below ``expected_gps_cn0_dbhz`` and satellite-count
      loss below ``expected_gps_satellites`` (only nodes reporting GPS).
    * link -- packet loss, plus weak desired-signal RSSI when reported.

    Each component blends the mean across nodes with the worst node
    (0.6/0.4), so a strong local effect counts even if distant nodes are
    quiet, while agreement across nodes still raises the score.  Component
    weights are renormalised over the components actually present, so a
    frame without GPS data is scored on spectrum + link alone.

    The raw score maps to ``none`` / ``suspected`` / ``confirmed`` via the
    thresholds, except that ``confirmed`` additionally requires a real
    spectrum noise rise: the aggregated spectrum score must reach
    ``confirmed_min_noise_score`` (default 0.20, as in the C++ detector).
    GPS/link degradation alone therefore cannot confirm jamming under any
    weight configuration -- with zero noise rise it can at most raise
    ``suspected``.  The reported level only changes after
    ``raise_frames`` consecutive frames at or above the higher level, and
    only drops after ``clear_frames`` consecutive frames scoring below the
    current threshold minus ``hysteresis_margin``.  A single spiky frame
    therefore never raises an alarm, and a borderline signal does not make
    the level flap.

    Bearing is estimated from excess-power-weighted *unit* direction
    vectors: each contributing node (rise above 1 dB, not on the origin)
    votes for the direction from the origin to itself with weight
    ``10 ** (rise_db / 10) - 1``, and the bearing is the compass direction
    of the weighted vector sum.  Using unit vectors means a node's
    distance from the origin cannot outvote a stronger rise on the
    opposite side -- a position centroid could point 180 degrees away
    from the strongest node in an asymmetric layout.  The power-weighted
    position centroid is still reported (``weighted_centroid_*``) as a
    diagnostic, but it does not determine the bearing and is not a source
    location.  The bearing is ``None`` (confidence 0) when fewer than two
    directional nodes contribute, or when their votes cancel (e.g. a
    symmetric layout with equal rise everywhere gives no direction).
    Confidence is strength-gated by the largest rise relative to
    ``noise_rise_full_scale_db``, so a barely-above-threshold rise yields
    a bearing with low confidence rather than a confident one.
    """

    def __init__(
        self,
        nodes: Iterable[RfSensorNode] | None = None,
        *,
        suspected_threshold: float = 0.35,
        confirmed_threshold: float = 0.65,
        raise_frames: int = 3,
        clear_frames: int = 3,
        hysteresis_margin: float = 0.05,
        spectrum_weight: float = 0.5,
        gps_weight: float = 0.3,
        link_weight: float = 0.2,
        expected_gps_cn0_dbhz: float = 42.0,
        expected_gps_satellites: int = 10,
        noise_rise_deadband_db: float = 3.0,
        noise_rise_full_scale_db: float = 20.0,
        confirmed_min_noise_score: float = 0.20,
    ) -> None:
        self._nodes: dict[str, RfSensorNode] = (
            self._validate_nodes(nodes) if nodes is not None else {}
        )
        self.suspected_threshold = _finite_float(
            "suspected_threshold", suspected_threshold, 0.0, 1.0
        )
        self.confirmed_threshold = _finite_float(
            "confirmed_threshold", confirmed_threshold, 0.0, 1.0
        )
        if not 0.0 < self.suspected_threshold < self.confirmed_threshold <= 1.0:
            raise ValueError(
                "thresholds must satisfy 0 < suspected < confirmed <= 1"
            )
        self.raise_frames = _bounded_int("raise_frames", raise_frames, 1, 10_000)
        self.clear_frames = _bounded_int("clear_frames", clear_frames, 1, 10_000)
        self.hysteresis_margin = _finite_float(
            "hysteresis_margin", hysteresis_margin, 0.0, 1.0
        )
        if self.hysteresis_margin >= self.suspected_threshold:
            raise ValueError(
                "hysteresis_margin must be smaller than suspected_threshold"
            )
        weights = {
            "spectrum_weight": spectrum_weight,
            "gps_weight": gps_weight,
            "link_weight": link_weight,
        }
        for name, weight in weights.items():
            _finite_float(name, weight, 0.0, 1e6)
        if sum(weights.values()) <= 0:
            raise ValueError("at least one component weight must be positive")
        self.spectrum_weight = float(spectrum_weight)
        self.gps_weight = float(gps_weight)
        self.link_weight = float(link_weight)
        self.expected_gps_cn0_dbhz = _finite_float(
            "expected_gps_cn0_dbhz", expected_gps_cn0_dbhz, 0.0, 70.0
        )
        self.expected_gps_satellites = _bounded_int(
            "expected_gps_satellites", expected_gps_satellites, 1, 64
        )
        self.noise_rise_deadband_db = _finite_float(
            "noise_rise_deadband_db", noise_rise_deadband_db, 0.0, 100.0
        )
        self.noise_rise_full_scale_db = _finite_float(
            "noise_rise_full_scale_db", noise_rise_full_scale_db, 0.0, 200.0
        )
        if self.noise_rise_full_scale_db <= self.noise_rise_deadband_db:
            raise ValueError(
                "noise_rise_full_scale_db must exceed noise_rise_deadband_db"
            )
        self.confirmed_min_noise_score = _finite_float(
            "confirmed_min_noise_score", confirmed_min_noise_score, 0.0, 1.0
        )

        self.alerts: list[dict] = []
        self._level: JammingLevel = "none"
        self._last_timestamp: float | None = None
        self._frames_at_or_above: dict[str, int] = {
            "suspected": 0,
            "confirmed": 0,
        }
        self._clear_count = 0
        self._clear_window_highest: JammingLevel = "none"

    # -- public state ------------------------------------------------------

    @property
    def level(self) -> JammingLevel:
        """Current debounced level."""
        return self._level

    @property
    def nodes(self) -> tuple[RfSensorNode, ...]:
        return tuple(self._nodes.values())

    def reset(self) -> None:
        """Clear level, debounce counters, alerts, and timestamp guard."""
        self.alerts.clear()
        self._level = "none"
        self._last_timestamp = None
        self._frames_at_or_above = {"suspected": 0, "confirmed": 0}
        self._clear_count = 0
        self._clear_window_highest = "none"

    # -- validation --------------------------------------------------------

    @staticmethod
    def _validate_nodes(
        nodes: Iterable[RfSensorNode],
    ) -> dict[str, RfSensorNode]:
        result: dict[str, RfSensorNode] = {}
        for node in nodes:
            if not isinstance(node, RfSensorNode):
                raise ValueError(
                    f"nodes must be RfSensorNode, got {type(node).__name__}"
                )
            if node.node_id in result:
                raise ValueError(f"duplicate node_id: {node.node_id}")
            result[node.node_id] = node
        return result

    # -- scoring -----------------------------------------------------------

    def _spectrum_node_score(self, obs: RfObservation) -> float:
        return _ramp(
            obs.noise_rise_db,
            self.noise_rise_deadband_db,
            self.noise_rise_full_scale_db,
        )

    def _gps_node_score(self, obs: RfObservation) -> float | None:
        parts: list[tuple[float, float]] = []  # (weight, score)
        if obs.gps_cn0_dbhz is not None:
            drop = self.expected_gps_cn0_dbhz - obs.gps_cn0_dbhz
            parts.append((0.65, _ramp(drop, 2.0, 15.0)))
        if obs.gps_satellites is not None:
            lost_fraction = (
                self.expected_gps_satellites - obs.gps_satellites
            ) / self.expected_gps_satellites
            parts.append((0.35, _clamp01(lost_fraction)))
        if not parts:
            return None
        return sum(w * s for w, s in parts) / sum(w for w, _ in parts)

    @staticmethod
    def _link_node_score(obs: RfObservation) -> float:
        loss_score = _ramp(obs.link_packet_loss, 0.02, 0.5)
        if obs.link_rssi_dbm is None:
            return loss_score
        # Weak desired-signal RSSI: fine at -75 dBm, saturated at -105.
        rssi_score = _ramp(-75.0 - obs.link_rssi_dbm, 0.0, 30.0)
        return 0.75 * loss_score + 0.25 * rssi_score

    @staticmethod
    def _aggregate(node_scores: list[float]) -> float:
        """Blend mean (agreement) with worst node (local effect)."""
        return 0.6 * (sum(node_scores) / len(node_scores)) + 0.4 * max(
            node_scores
        )

    def _raw_level(self, score: float, spectrum_score: float) -> JammingLevel:
        # Confirmed requires real noise-floor elevation as well as a high
        # fused score (mirrors the C++ confirmed_min_noise_score gate), so
        # GPS/link trouble alone -- congestion, antenna faults -- can at
        # most raise "suspected", whatever the component weights.
        if (
            score >= self.confirmed_threshold
            and spectrum_score >= self.confirmed_min_noise_score
        ):
            return "confirmed"
        if score >= self.suspected_threshold:
            return "suspected"
        return "none"

    # -- bearing -----------------------------------------------------------

    def _bearing(
        self,
        observations: list[RfObservation],
        nodes: dict[str, RfSensorNode],
    ) -> tuple[float | None, float, float | None, float | None]:
        """Excess-power-weighted unit-vector direction from the origin.

        Returns (bearing_deg, confidence, centroid_x_m, centroid_y_m).
        The centroid is the power-weighted mean node position, kept as a
        diagnostic only; the bearing comes from unit direction vectors so
        node distance cannot outvote rise strength.
        """
        contributing: list[tuple[RfSensorNode, float, float]] = []
        for obs in observations:
            node = nodes.get(obs.node_id)
            if node is None:
                continue
            rise = obs.noise_rise_db
            if rise <= 1.0:
                continue
            # Excess interference power relative to baseline, capped so a
            # single extreme reading cannot overflow or fully dominate.
            weight = 10.0 ** (min(rise, 60.0) / 10.0) - 1.0
            contributing.append((node, weight, rise))
        if len(contributing) < 2:
            return None, 0.0, None, None

        total_weight = sum(w for _, w, _ in contributing)
        centroid_x = (
            sum(node.x_m * w for node, w, _ in contributing) / total_weight
        )
        centroid_y = (
            sum(node.y_m * w for node, w, _ in contributing) / total_weight
        )

        # Directional votes: unit vectors from the origin, so only the
        # direction of each node matters, never its distance.  A node on
        # the origin has no direction and does not vote.
        directional = [
            (node, w, rise)
            for node, w, rise in contributing
            if hypot(node.x_m, node.y_m) > 1e-9
        ]
        if len(directional) < 2:
            return None, 0.0, centroid_x, centroid_y
        directional_weight = sum(w for _, w, _ in directional)
        unit_x = sum(
            w * node.x_m / hypot(node.x_m, node.y_m)
            for node, w, _ in directional
        )
        unit_y = sum(
            w * node.y_m / hypot(node.x_m, node.y_m)
            for node, w, _ in directional
        )
        resultant = hypot(unit_x, unit_y)
        coherence = (
            resultant / directional_weight if directional_weight > 0 else 0.0
        )
        if coherence < 1e-9:
            # Votes cancel (e.g. equal rise on opposite sides): no direction.
            return None, 0.0, centroid_x, centroid_y

        bearing = (degrees(atan2(unit_x, unit_y)) + 360.0) % 360.0

        # Confidence: more directional nodes, coherent votes, broad node
        # agreement, and a non-collinear layout all help, and the whole
        # value is strength-gated by the largest rise relative to full
        # scale, so a weak rise can only ever yield low confidence.
        count_factor = min(1.0, (len(directional) - 1) / 6.0)
        agreement = len(directional) / len(observations)
        geometry_factor = 0.5 + 0.5 * self._layout_isotropy(
            [node for node, _, _ in directional]
        )
        max_rise = max(rise for _, _, rise in directional)
        strength_factor = _clamp01(max_rise / self.noise_rise_full_scale_db)
        confidence = _clamp01(
            (0.25 + 0.75 * count_factor)
            * (0.35 + 0.65 * coherence)
            * (0.6 + 0.4 * agreement)
            * geometry_factor
            * strength_factor
        )
        return bearing, confidence, centroid_x, centroid_y

    @staticmethod
    def _layout_isotropy(nodes: list[RfSensorNode]) -> float:
        """0 for collinear nodes, 1 for an isotropic (e.g. square) layout."""
        if len(nodes) < 3:
            return 0.0
        mean_x = sum(n.x_m for n in nodes) / len(nodes)
        mean_y = sum(n.y_m for n in nodes) / len(nodes)
        sxx = sum((n.x_m - mean_x) ** 2 for n in nodes)
        syy = sum((n.y_m - mean_y) ** 2 for n in nodes)
        sxy = sum((n.x_m - mean_x) * (n.y_m - mean_y) for n in nodes)
        trace = sxx + syy
        if trace <= 0:
            return 0.0
        discriminant = sqrt(max(0.0, (sxx - syy) ** 2 + 4.0 * sxy**2))
        lambda_max = (trace + discriminant) / 2.0
        lambda_min = (trace - discriminant) / 2.0
        if lambda_max <= 0:
            return 0.0
        return sqrt(max(0.0, lambda_min) / lambda_max)

    # -- state machine -----------------------------------------------------

    def _advance_level(
        self, raw_level: JammingLevel, score: float
    ) -> JammingLevel | None:
        """Apply debounce/hysteresis; return new level if it changed."""
        for name in ("suspected", "confirmed"):
            if _LEVEL_ORDER[raw_level] >= _LEVEL_ORDER[name]:
                self._frames_at_or_above[name] += 1
            else:
                self._frames_at_or_above[name] = 0

        # Raising: highest level sustained for raise_frames wins.
        target: JammingLevel | None = None
        if (
            self._frames_at_or_above["confirmed"] >= self.raise_frames
            and _LEVEL_ORDER[self._level] < _LEVEL_ORDER["confirmed"]
        ):
            target = "confirmed"
        elif (
            self._frames_at_or_above["suspected"] >= self.raise_frames
            and self._level == "none"
        ):
            target = "suspected"
        if target is not None:
            self._level = target
            self._clear_count = 0
            self._clear_window_highest = "none"
            return target

        # Lowering: score must fall below the current threshold minus the
        # hysteresis margin for clear_frames in a row.  The level then
        # drops only to the highest raw level seen during that window, so
        # a mixed window downgrades conservatively, one step at a time.
        if self._level == "none":
            self._clear_count = 0
            return None
        threshold = (
            self.confirmed_threshold
            if self._level == "confirmed"
            else self.suspected_threshold
        )
        if score < threshold - self.hysteresis_margin:
            if self._clear_count == 0:
                self._clear_window_highest = raw_level
            elif _LEVEL_ORDER[raw_level] > _LEVEL_ORDER[
                self._clear_window_highest
            ]:
                self._clear_window_highest = raw_level
            self._clear_count += 1
            if self._clear_count >= self.clear_frames:
                self._level = self._clear_window_highest
                self._clear_count = 0
                self._clear_window_highest = "none"
                return self._level
        else:
            self._clear_count = 0
            self._clear_window_highest = "none"
        return None

    def _make_alert(
        self,
        previous: JammingLevel,
        new_level: JammingLevel,
        score: float,
        bearing_deg: float | None,
        bearing_confidence: float,
        centroid_x: float | None,
        centroid_y: float | None,
        timestamp: float,
    ) -> dict:
        if _LEVEL_ORDER[new_level] > _LEVEL_ORDER[previous]:
            message = f"RF jamming {new_level} (score {score:.2f})"
            if bearing_deg is not None:
                message += (
                    f", interference bearing {bearing_deg:.0f} deg"
                    f" (confidence {bearing_confidence:.2f})"
                )
        elif new_level == "none":
            message = f"RF jamming cleared (score {score:.2f})"
        else:
            message = (
                f"RF jamming downgraded to {new_level} (score {score:.2f})"
            )
        # Keys mirror models.Alert.to_dict() so these dicts can be merged
        # into an engine snapshot's alert list; jamming detail is extra.
        # x_m/y_m/distance_m stay None: the detector estimates a bearing
        # sector, not a source location, and the node centroid must not be
        # mistaken for one.  The centroid is reported under its own keys.
        return {
            "level": _ALERT_LEVEL[new_level],
            "message": message,
            "track_id": None,
            "kind": "rf_jamming",
            "classification": "unknown",
            "distance_m": None,
            "x_m": None,
            "y_m": None,
            "centroid_x_m": (
                None if centroid_x is None else round(centroid_x, 2)
            ),
            "centroid_y_m": (
                None if centroid_y is None else round(centroid_y, 2)
            ),
            "jamming_level": new_level,
            "previous_jamming_level": previous,
            "score": round(score, 4),
            "bearing_deg": (
                None if bearing_deg is None else round(bearing_deg, 2)
            ),
            "bearing_confidence": round(bearing_confidence, 4),
            "timestamp": timestamp,
        }

    # -- main entry point --------------------------------------------------

    def update(
        self,
        observations: Iterable[RfObservation],
        nodes: Iterable[RfSensorNode] | None = None,
    ) -> JammingAssessment:
        """Score one frame of observations and advance the state machine.

        ``nodes`` may be supplied per frame; otherwise the nodes given to
        the constructor are used (with neither, scoring still works but no
        bearing can be estimated).  Partial frames are allowed -- nodes
        that did not report are simply absent -- but every observation
        must belong to a known node when a node set is available.
        """
        frame = list(observations)
        if not frame:
            raise ValueError("observations must not be empty")
        seen: set[str] = set()
        for obs in frame:
            if not isinstance(obs, RfObservation):
                raise ValueError(
                    "observations must be RfObservation, "
                    f"got {type(obs).__name__}"
                )
            if obs.node_id in seen:
                raise ValueError(
                    f"duplicate observation for node_id: {obs.node_id}"
                )
            seen.add(obs.node_id)

        node_map = self._validate_nodes(nodes) if nodes is not None else self._nodes
        if node_map:
            unknown = seen - node_map.keys()
            if unknown:
                raise ValueError(
                    f"observations for unknown node_id(s): {sorted(unknown)}"
                )

        timestamp = max(obs.timestamp for obs in frame)
        if self._last_timestamp is not None and timestamp < self._last_timestamp:
            raise ValueError(
                "observation timestamps must not go backwards "
                f"({timestamp} < {self._last_timestamp})"
            )
        # _last_timestamp is only advanced once the frame is known to be
        # scoreable (below), so a rejected frame does not poison the guard
        # for a corrected retry at an earlier timestamp.

        spectrum_score = self._aggregate(
            [self._spectrum_node_score(obs) for obs in frame]
        )
        gps_node_scores = [
            score
            for obs in frame
            if (score := self._gps_node_score(obs)) is not None
        ]
        gps_score = (
            self._aggregate(gps_node_scores) if gps_node_scores else None
        )
        link_score = self._aggregate(
            [self._link_node_score(obs) for obs in frame]
        )

        components: list[tuple[float, float]] = [
            (self.spectrum_weight, spectrum_score),
            (self.link_weight, link_score),
        ]
        if gps_score is not None:
            components.append((self.gps_weight, gps_score))
        total_weight = sum(w for w, _ in components)
        if total_weight <= 0:
            raise ValueError(
                "component weights for the reported data sum to zero; "
                "enable spectrum/link weights or report GPS data"
            )
        score = _clamp01(
            sum(w * s for w, s in components) / total_weight
        )
        self._last_timestamp = timestamp
        raw_level = self._raw_level(score, spectrum_score)

        bearing_deg, bearing_confidence, centroid_x, centroid_y = self._bearing(
            frame, node_map
        )

        previous = self._level
        new_level = self._advance_level(raw_level, score)
        new_alerts: tuple[dict, ...] = ()
        if new_level is not None and new_level != previous:
            alert = self._make_alert(
                previous,
                new_level,
                score,
                bearing_deg,
                bearing_confidence,
                centroid_x,
                centroid_y,
                timestamp,
            )
            self.alerts.append(alert)
            new_alerts = (alert,)

        rises = [obs.noise_rise_db for obs in frame]
        return JammingAssessment(
            level=self._level,
            raw_level=raw_level,
            score=score,
            spectrum_score=spectrum_score,
            gps_score=gps_score,
            link_score=link_score,
            bearing_deg=bearing_deg,
            bearing_confidence=bearing_confidence,
            timestamp=timestamp,
            node_count=len(frame),
            max_noise_rise_db=max(rises),
            mean_noise_rise_db=sum(rises) / len(rises),
            weighted_centroid_x_m=centroid_x,
            weighted_centroid_y_m=centroid_y,
            alerts=new_alerts,
        )


# --------------------------------------------------------------------------
# Receive-only simulation
# --------------------------------------------------------------------------

def simulate_jammer(
    nodes: Iterable[RfSensorNode],
    jammer_x_m: float,
    jammer_y_m: float,
    *,
    power_dbm: float = -50.0,
    timestamp: float = 0.0,
    baseline_dbm: float = -95.0,
    reference_distance_m: float = 10.0,
    path_loss_exponent: float = 2.0,
    max_noise_rise_db: float = 45.0,
    gps_baseline_cn0_dbhz: float = 42.0,
    gps_baseline_satellites: int = 10,
    link_rssi_baseline_dbm: float = -65.0,
) -> list[RfObservation]:
    """Fabricate the observations passive nodes would report near a jammer.

    This models a hypothetical interference source; nothing is transmitted.
    ``power_dbm`` is the interference power a node would receive at
    ``reference_distance_m`` from the source.  Beyond that distance it
    falls off with a log-distance path-loss model
    (``10 * exponent * log10(d / reference)`` dB).  The received
    interference adds in linear power to the quiet baseline to give the
    noise floor; GPS C/N0, satellite count, packet loss, and desired-
    signal RSSI degrade smoothly with the resulting noise rise.

    The model is deterministic: identical inputs give identical outputs.
    """
    node_list = list(nodes)
    if not node_list:
        raise ValueError("nodes must not be empty")
    # Reuse the detector's node validation (types + duplicate ids).
    JammingDetector._validate_nodes(node_list)
    jammer_x = _finite_float("jammer_x_m", jammer_x_m, -1e7, 1e7)
    jammer_y = _finite_float("jammer_y_m", jammer_y_m, -1e7, 1e7)
    power = _finite_float("power_dbm", power_dbm, -200.0, 100.0)
    baseline = _finite_float("baseline_dbm", baseline_dbm, -200.0, 30.0)
    reference = _finite_float(
        "reference_distance_m", reference_distance_m, 1e-6, 1e7
    )
    exponent = _finite_float("path_loss_exponent", path_loss_exponent, 0.5, 8.0)
    max_rise = _finite_float("max_noise_rise_db", max_noise_rise_db, 0.0, 80.0)
    gps_cn0 = _finite_float(
        "gps_baseline_cn0_dbhz", gps_baseline_cn0_dbhz, 0.0, 70.0
    )
    gps_sats = _bounded_int(
        "gps_baseline_satellites", gps_baseline_satellites, 0, 64
    )
    rssi_baseline = _finite_float(
        "link_rssi_baseline_dbm", link_rssi_baseline_dbm, -200.0, 30.0
    )
    ts = _finite_float("timestamp", timestamp, 0.0, 1e12)

    observations: list[RfObservation] = []
    for node in node_list:
        distance = hypot(node.x_m - jammer_x, node.y_m - jammer_y)
        # No extra gain inside the reference distance.
        path_loss_db = 10.0 * exponent * log10(
            max(distance, reference) / reference
        )
        interference_dbm = power - path_loss_db
        # Linear-power sum of baseline noise + interference.
        combined_dbm = 10.0 * log10(
            10.0 ** (baseline / 10.0) + 10.0 ** (interference_dbm / 10.0)
        )
        rise_db = min(combined_dbm - baseline, max_rise)
        noise_floor = baseline + rise_db

        severity = _clamp01(rise_db / 30.0)
        cn0 = max(0.0, gps_cn0 - 25.0 * severity)
        satellites = max(
            0, min(gps_sats, round(gps_sats * (1.0 - 0.85 * severity)))
        )
        packet_loss = _clamp01(0.95 * severity**1.5)
        # Saturate at the observation model's receiver range: individually
        # valid extreme parameters (e.g. baseline 0 dBm with a 45 dB rise,
        # or an RSSI baseline of -200 dBm) must not make simulate_jammer
        # raise from RfObservation validation.
        noise_floor = min(30.0, max(-200.0, noise_floor))
        rssi = min(30.0, max(-200.0, rssi_baseline - 25.0 * severity))

        observations.append(
            RfObservation(
                node_id=node.node_id,
                noise_floor_dbm=noise_floor,
                baseline_dbm=baseline,
                gps_cn0_dbhz=cn0,
                gps_satellites=satellites,
                link_packet_loss=packet_loss,
                link_rssi_dbm=rssi,
                timestamp=ts,
            )
        )
    return observations


__all__ = [
    "JammingAssessment",
    "JammingDetector",
    "JammingLevel",
    "RfObservation",
    "RfSensorNode",
    "simulate_jammer",
]
