#include "radar_capture/jamming.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace radar_capture {
namespace {

constexpr double kPi = 3.14159265358979323846;
// Sanity bounds for validation: generous physical ranges, meant to reject
// corrupt/non-finite sensor data rather than clip legitimate readings.
constexpr double kMaxNodeDistanceM = 1.0e6;
constexpr double kMinDbm = -200.0;
constexpr double kMaxDbm = 0.0;
constexpr double kMaxCn0Dbhz = 70.0;
constexpr int kMaxSatellites = 64;

double clamp01(double v) { return std::min(1.0, std::max(0.0, v)); }

// 0 at/below `start`, 1 at/above `full`, linear between (start < full).
double ramp_up(double value, double start, double full) {
    return clamp01((value - start) / (full - start));
}

// 0 at/above `good`, 1 at/below `bad`, linear between (bad < good).
double ramp_down(double value, double good, double bad) {
    return clamp01((good - value) / (good - bad));
}

// Peak-mean blend across nodes: one strongly affected node matters, but a
// full component score needs broad corroboration.
double blend(double sum, double peak, std::size_t count) {
    if (count == 0) return 0.0;
    return 0.5 * (sum / static_cast<double>(count)) + 0.5 * peak;
}

void require_finite(double v, const char* what) {
    if (!std::isfinite(v)) {
        throw std::invalid_argument(std::string(what) + " must be finite");
    }
}

void require_dbm(double v, const char* what) {
    require_finite(v, what);
    if (v < kMinDbm || v > kMaxDbm) {
        throw std::invalid_argument(std::string(what) +
                                    " must be within [-200, 0] dBm");
    }
}

}  // namespace

const char* to_string(JammingLevel level) {
    switch (level) {
        case JammingLevel::None: return "none";
        case JammingLevel::Suspected: return "suspected";
        case JammingLevel::Confirmed: return "confirmed";
    }
    return "none";
}

JammingDetector::JammingDetector(std::vector<RfSensorNode> nodes,
                                 JammingConfig config)
    : cfg_(config), nodes_(std::move(nodes)) {
    const double numeric[] = {cfg_.noise_rise_start_db, cfg_.noise_rise_full_db,
                              cfg_.gps_cn0_good_dbhz, cfg_.gps_cn0_bad_dbhz,
                              cfg_.packet_loss_start, cfg_.packet_loss_full,
                              cfg_.weight_noise, cfg_.weight_gps,
                              cfg_.weight_packet_loss, cfg_.clear_threshold,
                              cfg_.suspected_threshold,
                              cfg_.confirmed_exit_threshold,
                              cfg_.confirmed_threshold,
                              cfg_.confirmed_min_noise_score};
    for (double v : numeric) require_finite(v, "jamming config values");

    if (cfg_.noise_rise_start_db < 0.0 ||
        cfg_.noise_rise_start_db >= cfg_.noise_rise_full_db) {
        throw std::invalid_argument(
            "noise rise thresholds must satisfy 0 <= start < full");
    }
    if (cfg_.gps_cn0_bad_dbhz < 0.0 ||
        cfg_.gps_cn0_bad_dbhz >= cfg_.gps_cn0_good_dbhz ||
        cfg_.gps_cn0_good_dbhz > kMaxCn0Dbhz) {
        throw std::invalid_argument(
            "GPS C/N0 thresholds must satisfy 0 <= bad < good <= 70");
    }
    if (cfg_.gps_satellites_bad < 0 ||
        cfg_.gps_satellites_bad >= cfg_.gps_satellites_good ||
        cfg_.gps_satellites_good > kMaxSatellites) {
        throw std::invalid_argument(
            "GPS satellite thresholds must satisfy 0 <= bad < good <= 64");
    }
    if (cfg_.packet_loss_start < 0.0 ||
        cfg_.packet_loss_start >= cfg_.packet_loss_full ||
        cfg_.packet_loss_full > 1.0) {
        throw std::invalid_argument(
            "packet loss thresholds must satisfy 0 <= start < full <= 1");
    }
    // Upper bound mirrors the Python detector: unbounded finite weights
    // (e.g. 1e308 each) overflow the weighted sum to inf/inf and would
    // silently score 0 instead of raising.
    if (cfg_.weight_noise < 0.0 || cfg_.weight_gps < 0.0 ||
        cfg_.weight_packet_loss < 0.0 || cfg_.weight_noise > 1.0e6 ||
        cfg_.weight_gps > 1.0e6 || cfg_.weight_packet_loss > 1.0e6 ||
        cfg_.weight_noise + cfg_.weight_gps + cfg_.weight_packet_loss <= 0.0) {
        throw std::invalid_argument(
            "fusion weights must be within [0, 1e6] with a positive sum");
    }
    if (cfg_.clear_threshold < 0.0 ||
        cfg_.clear_threshold >= cfg_.suspected_threshold ||
        cfg_.suspected_threshold > cfg_.confirmed_exit_threshold ||
        cfg_.confirmed_exit_threshold >= cfg_.confirmed_threshold ||
        cfg_.confirmed_threshold > 1.0) {
        throw std::invalid_argument(
            "level thresholds must satisfy 0 <= clear < suspected <= "
            "confirmed_exit < confirmed <= 1");
    }
    if (cfg_.confirmed_min_noise_score < 0.0 ||
        cfg_.confirmed_min_noise_score > 1.0) {
        throw std::invalid_argument(
            "confirmed_min_noise_score must be within [0, 1]");
    }
    if (cfg_.suspected_frames == 0 || cfg_.confirmed_frames == 0 ||
        cfg_.clear_frames == 0) {
        throw std::invalid_argument("debounce frame counts must be >= 1");
    }

    if (nodes_.empty()) {
        throw std::invalid_argument("at least one RF sensor node is required");
    }
    std::unordered_set<std::string> seen;
    for (const auto& node : nodes_) {
        if (node.id.empty()) {
            throw std::invalid_argument("RF sensor node id must not be empty");
        }
        if (!seen.insert(node.id).second) {
            throw std::invalid_argument("duplicate RF sensor node id: " +
                                        node.id);
        }
        require_finite(node.x_m, "node x_m");
        require_finite(node.y_m, "node y_m");
        if (std::hypot(node.x_m, node.y_m) > kMaxNodeDistanceM) {
            throw std::invalid_argument("RF sensor node position out of range");
        }
    }
}

void JammingDetector::reset() {
    level_ = JammingLevel::None;
    above_suspected_ = 0;
    above_confirmed_ = 0;
    below_exit_ = 0;
}

JammingAssessment JammingDetector::update(
    const std::vector<RfObservation>& observations) {
    if (observations.empty()) {
        throw std::invalid_argument(
            "at least one RF observation is required per frame");
    }
    std::unordered_map<std::string, const RfSensorNode*> by_id;
    by_id.reserve(nodes_.size() * 2);
    for (const auto& node : nodes_) by_id.emplace(node.id, &node);

    std::unordered_set<std::string> seen;
    double noise_sum = 0.0, noise_peak = 0.0;
    double gps_sum = 0.0, gps_peak = 0.0;
    std::size_t gps_count = 0;
    double loss_sum = 0.0, loss_peak = 0.0;
    double rise_sum = 0.0;
    double max_rise = 0.0;
    bool first_rise = true;
    std::size_t elevated = 0;
    std::optional<double> weakest_rssi;

    // Bearing: excess-power-weighted unit direction vectors from the
    // origin (never node positions, so distance cannot outvote rise).
    double weight_sum = 0.0;
    double unit_x = 0.0, unit_y = 0.0;
    std::size_t directional_elevated = 0;
    double directional_max_rise = 0.0;

    for (const auto& obs : observations) {
        auto it = by_id.find(obs.node_id);
        if (it == by_id.end()) {
            throw std::invalid_argument("observation for unknown node: " +
                                        obs.node_id);
        }
        if (!seen.insert(obs.node_id).second) {
            throw std::invalid_argument(
                "duplicate observation for node in one frame: " + obs.node_id);
        }
        const RfSensorNode& node = *it->second;

        require_dbm(obs.noise_floor_dbm, "noise_floor_dbm");
        require_dbm(obs.baseline_dbm, "baseline_dbm");
        require_finite(obs.link_packet_loss, "link_packet_loss");
        if (obs.link_packet_loss < 0.0 || obs.link_packet_loss > 1.0) {
            throw std::invalid_argument(
                "link_packet_loss must be within [0, 1]");
        }
        if (obs.gps_cn0_dbhz) {
            require_finite(*obs.gps_cn0_dbhz, "gps_cn0_dbhz");
            if (*obs.gps_cn0_dbhz < 0.0 || *obs.gps_cn0_dbhz > kMaxCn0Dbhz) {
                throw std::invalid_argument(
                    "gps_cn0_dbhz must be within [0, 70]");
            }
        }
        if (obs.gps_satellites &&
            (*obs.gps_satellites < 0 ||
             *obs.gps_satellites > kMaxSatellites)) {
            throw std::invalid_argument(
                "gps_satellites must be within [0, 64]");
        }
        if (obs.link_rssi_dbm) {
            require_dbm(*obs.link_rssi_dbm, "link_rssi_dbm");
            if (!weakest_rssi || *obs.link_rssi_dbm < *weakest_rssi) {
                weakest_rssi = obs.link_rssi_dbm;
            }
        }

        const double rise = obs.noise_floor_dbm - obs.baseline_dbm;
        rise_sum += rise;
        if (first_rise || rise > max_rise) max_rise = rise;
        first_rise = false;
        if (rise >= cfg_.noise_rise_start_db) ++elevated;

        const double noise = ramp_up(rise, cfg_.noise_rise_start_db,
                                     cfg_.noise_rise_full_db);
        noise_sum += noise;
        noise_peak = std::max(noise_peak, noise);

        if (obs.gps_cn0_dbhz || obs.gps_satellites) {
            double gps = 0.0;
            if (obs.gps_cn0_dbhz) {
                gps = std::max(gps, ramp_down(*obs.gps_cn0_dbhz,
                                              cfg_.gps_cn0_good_dbhz,
                                              cfg_.gps_cn0_bad_dbhz));
            }
            if (obs.gps_satellites) {
                gps = std::max(
                    gps, ramp_down(static_cast<double>(*obs.gps_satellites),
                                   static_cast<double>(cfg_.gps_satellites_good),
                                   static_cast<double>(cfg_.gps_satellites_bad)));
            }
            gps_sum += gps;
            gps_peak = std::max(gps_peak, gps);
            ++gps_count;
        }

        const double loss = ramp_up(obs.link_packet_loss,
                                    cfg_.packet_loss_start,
                                    cfg_.packet_loss_full);
        loss_sum += loss;
        loss_peak = std::max(loss_peak, loss);

        const double dist = std::hypot(node.x_m, node.y_m);
        if (rise > 0.0 && dist > 1e-9) {
            // Excess interference power relative to baseline, capped as
            // in the Python detector so one extreme reading cannot
            // overflow or fully dominate.
            const double weight =
                std::pow(10.0, std::min(rise, 60.0) / 10.0) - 1.0;
            weight_sum += weight;
            unit_x += weight * node.x_m / dist;
            unit_y += weight * node.y_m / dist;
            directional_max_rise = std::max(directional_max_rise, rise);
            if (rise >= cfg_.noise_rise_start_db) ++directional_elevated;
        }
    }

    const std::size_t count = observations.size();
    JammingAssessment out;
    out.noise_score = blend(noise_sum, noise_peak, count);
    out.packet_loss_score = blend(loss_sum, loss_peak, count);
    out.gps_present = gps_count > 0;
    out.gps_score = blend(gps_sum, gps_peak, gps_count);

    double weighted = cfg_.weight_noise * out.noise_score +
                      cfg_.weight_packet_loss * out.packet_loss_score;
    double weight_total = cfg_.weight_noise + cfg_.weight_packet_loss;
    if (out.gps_present) {
        weighted += cfg_.weight_gps * out.gps_score;
        weight_total += cfg_.weight_gps;
    }
    // weight_total can only be 0 if the sole positive weight is GPS and no
    // node reported it; then there is no evidence either way, score 0.
    out.score = weight_total > 0.0 ? clamp01(weighted / weight_total) : 0.0;

    out.max_noise_rise_db = max_rise;
    out.mean_noise_rise_db = rise_sum / static_cast<double>(count);
    out.nodes_reporting = count;
    out.nodes_elevated = elevated;
    out.weakest_link_rssi_dbm = weakest_rssi;

    // A bearing needs at least two elevated directional nodes: a single
    // elevated node (however strong) is suppressed rather than reported
    // with high confidence, matching the Python detector's two-node rule.
    if (directional_elevated >= 2 && weight_sum > 0.0) {
        const double coherence =
            std::hypot(unit_x, unit_y) / weight_sum;  // 0..1
        if (coherence >= 1e-9) {
            double deg = std::atan2(unit_x, unit_y) * 180.0 / kPi;
            if (deg < 0.0) deg += 360.0;  // 0=N, 90=E, clockwise
            out.bearing_deg = deg;
            const double strength =
                clamp01(directional_max_rise / cfg_.noise_rise_full_db);
            out.bearing_confidence = clamp01(coherence * strength);
        }
    }

    const bool confirmed_candidate =
        out.score >= cfg_.confirmed_threshold &&
        out.noise_score >= cfg_.confirmed_min_noise_score;
    out.instantaneous_level =
        confirmed_candidate ? JammingLevel::Confirmed
        : out.score >= cfg_.suspected_threshold ? JammingLevel::Suspected
                                                : JammingLevel::None;

    // Debounce counters.
    if (confirmed_candidate) {
        ++above_confirmed_;
        ++above_suspected_;
    } else if (out.score >= cfg_.suspected_threshold) {
        above_confirmed_ = 0;
        ++above_suspected_;
    } else {
        above_confirmed_ = 0;
        above_suspected_ = 0;
    }
    // Hysteresis exit thresholds sit below the entry thresholds.
    const bool below_exit =
        (level_ == JammingLevel::Confirmed &&
         out.score < cfg_.confirmed_exit_threshold) ||
        (level_ == JammingLevel::Suspected &&
         out.score < cfg_.clear_threshold);
    below_exit_ = below_exit ? below_exit_ + 1 : 0;

    // Transitions: upgrades first, then a debounced step-down.
    if (above_confirmed_ >= cfg_.confirmed_frames) {
        level_ = JammingLevel::Confirmed;
        below_exit_ = 0;
    } else if (level_ == JammingLevel::None &&
               above_suspected_ >= cfg_.suspected_frames) {
        level_ = JammingLevel::Suspected;
        below_exit_ = 0;
    } else if (level_ != JammingLevel::None &&
               below_exit_ >= cfg_.clear_frames) {
        // Confirmed steps down to Suspected while some evidence remains;
        // below the clear threshold the alarm clears entirely.
        level_ = (level_ == JammingLevel::Confirmed &&
                  out.score >= cfg_.clear_threshold)
                     ? JammingLevel::Suspected
                     : JammingLevel::None;
        below_exit_ = 0;
    }

    out.level = level_;
    out.consecutive_suspected_frames = above_suspected_;
    out.consecutive_confirmed_frames = above_confirmed_;
    out.consecutive_clear_frames = below_exit_;

    char buf[192];
    if (out.bearing_deg) {
        std::snprintf(buf, sizeof(buf),
                      "RF jamming %s: score %.2f, bearing %.0f deg "
                      "(confidence %.2f), max noise rise %.1f dB",
                      to_string(level_), out.score, *out.bearing_deg,
                      out.bearing_confidence, out.max_noise_rise_db);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "RF jamming %s: score %.2f, max noise rise %.1f dB",
                      to_string(level_), out.score, out.max_noise_rise_db);
    }
    out.message = buf;
    return out;
}

}  // namespace radar_capture
