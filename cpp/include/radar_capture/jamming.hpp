#pragma once

// Radar Capture RF jamming detection (defensive detection / alerting only).
//
// This module passively scores sensor observations (noise-floor rise, GPS
// degradation, link packet loss) to warn an operator that RF interference /
// jamming may be present. It contains NO jamming, transmission, targeting,
// interception, or weapon function of any kind: it only reads measurements
// supplied by the caller and reports a level, a score, and a coarse bearing
// sector estimate for operator awareness (e.g. to reposition sensors or fall
// back to wired links). The bearing is a rough direction hint, not a precise
// geolocation.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace radar_capture {

// A passive RF sensor node at a known position relative to the protected
// site origin. Coordinates follow the tracker convention: +x east, +y north,
// metres.
struct RfSensorNode {
    std::string id;
    double x_m = 0.0;
    double y_m = 0.0;
};

// One passive observation frame from a single node. All values are measured
// by the caller's hardware; nothing is transmitted by this library.
struct RfObservation {
    std::string node_id;
    double noise_floor_dbm = -100.0;  // current measured noise floor
    double baseline_dbm = -100.0;     // node's quiet-time noise floor baseline
    std::optional<double> gps_cn0_dbhz;      // mean carrier-to-noise density
    std::optional<int> gps_satellites;       // satellites tracked/used
    double link_packet_loss = 0.0;           // 0..1 fraction of packets lost
    std::optional<double> link_rssi_dbm;     // diagnostic only, not scored
};

enum class JammingLevel { None, Suspected, Confirmed };

const char* to_string(JammingLevel level);  // "none" / "suspected" / "confirmed"

struct JammingConfig {
    // Noise-rise component: rise <= start scores 0, rise >= full scores 1,
    // linear in between. Rise is noise_floor_dbm - baseline_dbm.
    double noise_rise_start_db = 3.0;
    double noise_rise_full_db = 15.0;

    // GPS component: C/N0 >= good scores 0, <= bad scores 1; satellite
    // count >= good scores 0, <= bad scores 1. When both are reported the
    // worse (larger) sub-score is used, so either indicator collapsing is
    // enough to raise the component.
    double gps_cn0_good_dbhz = 40.0;
    double gps_cn0_bad_dbhz = 25.0;
    int gps_satellites_good = 8;
    int gps_satellites_bad = 3;

    // Packet-loss component: loss <= start scores 0, >= full scores 1.
    double packet_loss_start = 0.05;
    double packet_loss_full = 0.50;

    // Fusion weights. Renormalised over the components actually present
    // (e.g. if no node reports GPS, noise and packet loss share the weight).
    double weight_noise = 0.5;
    double weight_gps = 0.3;
    double weight_packet_loss = 0.2;

    // Level thresholds on the fused 0..1 score, with hysteresis: entering
    // Suspected needs score >= suspected_threshold, but an established
    // Suspected only clears below clear_threshold; likewise Confirmed is
    // entered at confirmed_threshold and held while score stays at or above
    // confirmed_exit_threshold, stepping down to Suspected after sustained
    // evidence below that. Requires
    // clear < suspected <= confirmed_exit < confirmed.
    double clear_threshold = 0.20;
    double suspected_threshold = 0.35;
    double confirmed_exit_threshold = 0.50;
    double confirmed_threshold = 0.65;

    // A Confirmed level additionally requires real noise-floor elevation,
    // so packet loss / GPS trouble alone (congestion, antenna faults) can
    // at most raise Suspected under any weight configuration.
    double confirmed_min_noise_score = 0.20;

    // Debounce: consecutive frames needed to enter Suspected / Confirmed,
    // and consecutive frames below the current level's exit threshold
    // needed to step down. A single-frame spike never raises an alarm.
    std::uint32_t suspected_frames = 2;
    std::uint32_t confirmed_frames = 3;
    std::uint32_t clear_frames = 3;
};

struct JammingAssessment {
    double score = 0.0;              // fused 0..1 jamming-likelihood score
    double noise_score = 0.0;        // 0..1 components (see aggregation note)
    double gps_score = 0.0;          // meaningful only when gps_present
    double packet_loss_score = 0.0;
    bool gps_present = false;        // at least one node reported GPS data

    JammingLevel level = JammingLevel::None;              // debounced state
    JammingLevel instantaneous_level = JammingLevel::None;  // this frame only

    // Coarse direction of the interference source sector (0 = north,
    // 90 = east, clockwise): direction of the excess-power-weighted sum
    // of unit vectors from the origin to each node, where a node's weight
    // is 10^(rise_db/10) - 1. Unit vectors mean a node's distance cannot
    // outvote a stronger rise on the opposite side (a position centroid
    // could point 180 degrees from the strongest node in an asymmetric
    // layout). nullopt unless at least two directional (off-origin)
    // nodes are elevated (rise >= noise_rise_start_db) -- a single
    // elevated node gives no bearing -- or when the votes cancel (e.g.
    // equal rise on opposite sides). Treat as a sector hint, not a
    // location; no source position or range is estimated.
    std::optional<double> bearing_deg;
    // 0..1: directional coherence of the weighted unit vectors, scaled
    // by how strong the largest rise is relative to noise_rise_full_db,
    // so a weak rise yields low confidence. 0 when there is no bearing.
    double bearing_confidence = 0.0;

    double max_noise_rise_db = 0.0;
    double mean_noise_rise_db = 0.0;
    std::size_t nodes_reporting = 0;
    std::size_t nodes_elevated = 0;  // rise >= noise_rise_start_db
    std::optional<double> weakest_link_rssi_dbm;

    // Debounce counters after this frame (consecutive frames at/above the
    // suspected / confirmed thresholds, and below the current exit level).
    std::uint32_t consecutive_suspected_frames = 0;
    std::uint32_t consecutive_confirmed_frames = 0;
    std::uint32_t consecutive_clear_frames = 0;

    std::string message;
};

// Stateful detector: feed one frame of observations (at most one per node)
// per update() call. Component scores aggregate across nodes as
// 0.5 * mean + 0.5 * max, so one strongly affected node matters but full
// scores need broad corroboration. Invalid configuration, nodes, or
// observations throw std::invalid_argument (mirroring Tracker).
class JammingDetector {
  public:
    explicit JammingDetector(std::vector<RfSensorNode> nodes,
                             JammingConfig config = {});

    const JammingConfig& config() const { return cfg_; }
    std::size_t node_count() const { return nodes_.size(); }
    JammingLevel level() const { return level_; }

    // Score one frame and advance the hysteresis/debounce state machine.
    // Throws on an empty frame (no data must not silently clear an alarm),
    // unknown or duplicated node ids, and non-finite / out-of-range values.
    JammingAssessment update(const std::vector<RfObservation>& observations);

    // Forget the current level and all debounce counters.
    void reset();

  private:
    JammingConfig cfg_;
    std::vector<RfSensorNode> nodes_;
    JammingLevel level_ = JammingLevel::None;
    std::uint32_t above_suspected_ = 0;
    std::uint32_t above_confirmed_ = 0;
    std::uint32_t below_exit_ = 0;
};

}  // namespace radar_capture
