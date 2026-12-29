// Dependency-free assertions for defensive RF jamming detection.
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "radar_capture/jamming.hpp"

namespace rc = radar_capture;

static int failures = 0;
#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);  \
            ++failures;                                                 \
        }                                                               \
    } while (0)
#define CHECK_NEAR(a, b, eps) CHECK(std::abs((a) - (b)) < (eps))

template <typename F>
static bool throws_invalid(F&& f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

static std::vector<rc::RfSensorNode> compass_nodes() {
    return {{"N", 0.0, 1000.0},
            {"E", 1000.0, 0.0},
            {"S", 0.0, -1000.0},
            {"W", -1000.0, 0.0}};
}

static rc::RfObservation obs(const char* id, double rise_db,
                             std::optional<double> cn0 = 45.0,
                             std::optional<int> sats = 10,
                             double loss = 0.0) {
    rc::RfObservation o;
    o.node_id = id;
    o.baseline_dbm = -100.0;
    o.noise_floor_dbm = -100.0 + rise_db;
    o.gps_cn0_dbhz = cn0;
    o.gps_satellites = sats;
    o.link_packet_loss = loss;
    return o;
}

// Same observation on all four compass nodes.
static std::vector<rc::RfObservation> uniform(double rise_db,
                                              std::optional<double> cn0,
                                              std::optional<int> sats,
                                              double loss) {
    return {obs("N", rise_db, cn0, sats, loss), obs("E", rise_db, cn0, sats, loss),
            obs("S", rise_db, cn0, sats, loss), obs("W", rise_db, cn0, sats, loss)};
}

static auto quiet() { return uniform(0.0, 45.0, 10, 0.0); }
static auto strong() { return uniform(20.0, 20.0, 2, 0.8); }
// Every component scores 0.5 (GPS: max(C/N0 0.5, sats 0.4)).
static auto medium() { return uniform(9.0, 32.5, 6, 0.275); }
// Every component scores 0.27: inside the hysteresis band [clear, suspected).
static auto band() { return uniform(6.24, 35.95, 7, 0.1715); }
// Score 0.55: below confirmed entry (0.65) but inside its hysteresis band
// [confirmed_exit 0.50, confirmed). Score 0.45: below the exit threshold.
static auto hold55() { return uniform(9.6, 31.75, 6, 0.2975); }
static auto drop45() { return uniform(8.4, 33.25, 6, 0.2525); }

int main() {
    CHECK(std::string(rc::to_string(rc::JammingLevel::None)) == "none");
    CHECK(std::string(rc::to_string(rc::JammingLevel::Suspected)) == "suspected");
    CHECK(std::string(rc::to_string(rc::JammingLevel::Confirmed)) == "confirmed");

    // Quiet environment: zero score, no bearing, stays None.
    {
        rc::JammingDetector d(compass_nodes());
        auto r = d.update(quiet());
        CHECK_NEAR(r.score, 0.0, 1e-9);
        CHECK(r.level == rc::JammingLevel::None);
        CHECK(r.instantaneous_level == rc::JammingLevel::None);
        CHECK(!r.bearing_deg.has_value());
        CHECK_NEAR(r.bearing_confidence, 0.0, 1e-9);
        CHECK(r.gps_present);
        CHECK(r.nodes_reporting == 4u);
        CHECK(r.nodes_elevated == 0u);
        CHECK(d.level() == rc::JammingLevel::None);
    }

    // Strong uniform interference: score 1, instantaneous Confirmed, but
    // debounce delays the alarm: None -> Suspected -> Confirmed.
    {
        rc::JammingDetector d(compass_nodes());
        auto r = d.update(strong());
        CHECK_NEAR(r.score, 1.0, 1e-9);
        CHECK_NEAR(r.noise_score, 1.0, 1e-9);
        CHECK_NEAR(r.gps_score, 1.0, 1e-9);
        CHECK_NEAR(r.packet_loss_score, 1.0, 1e-9);
        CHECK(r.instantaneous_level == rc::JammingLevel::Confirmed);
        CHECK(r.level == rc::JammingLevel::None);
        CHECK(r.nodes_elevated == 4u);
        CHECK_NEAR(r.max_noise_rise_db, 20.0, 1e-9);
        r = d.update(strong());
        CHECK(r.level == rc::JammingLevel::Suspected);
        CHECK(r.consecutive_confirmed_frames == 2u);
        r = d.update(strong());
        CHECK(r.level == rc::JammingLevel::Confirmed);
        CHECK(r.consecutive_confirmed_frames == 3u);
        // Equal rise on all sides: unit-vector votes cancel, no bearing.
        CHECK(!r.bearing_deg.has_value());
    }

    // Medium evidence scores ~0.5 and can only reach Suspected.
    {
        rc::JammingDetector d(compass_nodes());
        auto r = d.update(medium());
        CHECK_NEAR(r.score, 0.5, 1e-9);
        CHECK(r.instantaneous_level == rc::JammingLevel::Suspected);
        CHECK(r.level == rc::JammingLevel::None);
        r = d.update(medium());
        CHECK(r.level == rc::JammingLevel::Suspected);
        for (int i = 0; i < 5; ++i) r = d.update(medium());
        CHECK(r.level == rc::JammingLevel::Suspected);
    }

    // Hysteresis + debounced step-down: Confirmed holds indefinitely inside
    // its hysteresis band (score 0.55), steps down to Suspected after 3
    // frames below the exit threshold (score 0.45); Suspected then holds
    // indefinitely inside its band and clears only after 3 quiet frames.
    {
        rc::JammingDetector d(compass_nodes());
        d.update(strong());
        d.update(strong());
        CHECK(d.update(strong()).level == rc::JammingLevel::Confirmed);
        for (int i = 0; i < 4; ++i) {
            auto held = d.update(hold55());
            CHECK_NEAR(held.score, 0.55, 1e-9);
            CHECK(held.level == rc::JammingLevel::Confirmed);
        }
        CHECK(d.update(drop45()).level == rc::JammingLevel::Confirmed);
        CHECK(d.update(drop45()).level == rc::JammingLevel::Confirmed);
        auto r = d.update(drop45());
        CHECK_NEAR(r.score, 0.45, 1e-9);
        CHECK(r.level == rc::JammingLevel::Suspected);
        for (int i = 0; i < 4; ++i) r = d.update(band());
        CHECK_NEAR(r.score, 0.27, 1e-9);
        CHECK(r.level == rc::JammingLevel::Suspected);
        CHECK(d.update(quiet()).level == rc::JammingLevel::Suspected);
        CHECK(d.update(quiet()).level == rc::JammingLevel::Suspected);
        r = d.update(quiet());
        CHECK(r.level == rc::JammingLevel::None);
    }

    // A single-frame spike never alarms and does not bank progress.
    {
        rc::JammingDetector d(compass_nodes());
        CHECK(d.update(strong()).level == rc::JammingLevel::None);
        auto r = d.update(quiet());
        CHECK(r.level == rc::JammingLevel::None);
        CHECK(r.consecutive_suspected_frames == 0u);
        CHECK(r.consecutive_confirmed_frames == 0u);
        CHECK(d.update(strong()).level == rc::JammingLevel::None);
        CHECK(d.update(strong()).level == rc::JammingLevel::Suspected);
    }

    // Bearing from excess-power-weighted unit vectors (0=N, 90=E,
    // clockwise). A single elevated node gives no bearing at all,
    // however strong: direction needs corroboration from a second
    // elevated node.
    {
        rc::JammingDetector d(compass_nodes());
        auto east = quiet();
        east[1] = obs("E", 20.0);  // only the east node is elevated
        auto r = d.update(east);
        CHECK(!r.bearing_deg.has_value());
        CHECK_NEAR(r.bearing_confidence, 0.0, 1e-9);
        CHECK(r.nodes_elevated == 1u);
        CHECK_NEAR(r.mean_noise_rise_db, 5.0, 1e-9);
        // A second, merely positive (not elevated) node does not unlock
        // a bearing either.
        auto east_weak_north = quiet();
        east_weak_north[1] = obs("E", 20.0);
        east_weak_north[0] = obs("N", 1.5);
        r = d.update(east_weak_north);
        CHECK(!r.bearing_deg.has_value());
        CHECK_NEAR(r.bearing_confidence, 0.0, 1e-9);
    }
    {
        // Asymmetric-layout regression: close east node, strong rise;
        // far west node, weaker rise. A position centroid would sit far
        // west (distance outvoting strength) and point 180 degrees from
        // the strongest node; unit-vector voting must point east.
        rc::JammingDetector d({{"E-CLOSE", 100.0, 0.0},
                               {"W-FAR", -10000.0, 0.0}});
        auto r = d.update({obs("E-CLOSE", 20.0), obs("W-FAR", 10.0)});
        CHECK(r.bearing_deg.has_value());
        CHECK_NEAR(*r.bearing_deg, 90.0, 1e-6);
        // Coherence (99 - 9) / (99 + 9) at full strength.
        CHECK_NEAR(r.bearing_confidence, 90.0 / 108.0, 1e-9);
    }
    {
        rc::JammingDetector d(compass_nodes());
        auto ne = quiet();
        ne[0] = obs("N", 15.0);
        ne[1] = obs("E", 15.0);
        auto r = d.update(ne);
        CHECK(r.bearing_deg.has_value());
        CHECK_NEAR(*r.bearing_deg, 45.0, 1e-6);
        CHECK(r.bearing_confidence > 0.6 && r.bearing_confidence < 0.8);
    }
    {
        rc::JammingDetector d(compass_nodes());
        auto west = quiet();
        west[3] = obs("W", 15.0);
        auto r = d.update(west);
        // Single elevated node: bearing suppressed (see above).
        CHECK(!r.bearing_deg.has_value());
        CHECK_NEAR(r.bearing_confidence, 0.0, 1e-9);
        // Symmetric east+west rise cancels: no bearing, zero confidence.
        auto both = quiet();
        both[1] = obs("E", 15.0);
        both[3] = obs("W", 15.0);
        r = d.update(both);
        CHECK(!r.bearing_deg.has_value());
        CHECK_NEAR(r.bearing_confidence, 0.0, 1e-9);
        // A weak rise on one node only: no bearing. Two weak-but-
        // elevated nodes point, but with strength-gated low confidence.
        auto weak = quiet();
        weak[1] = obs("E", 1.5);
        r = d.update(weak);
        CHECK(!r.bearing_deg.has_value());
        CHECK_NEAR(r.bearing_confidence, 0.0, 1e-9);
        auto weak_pair = quiet();
        weak_pair[0] = obs("N", 3.0);
        weak_pair[1] = obs("E", 3.0);
        r = d.update(weak_pair);
        CHECK(r.bearing_deg.has_value());
        CHECK_NEAR(*r.bearing_deg, 45.0, 1e-6);
        CHECK(r.bearing_confidence < 0.2);
    }
    {
        // A lone node on the origin has no direction to report.
        rc::JammingDetector d({{"C", 0.0, 0.0}});
        auto r = d.update({obs("C", 20.0, 20.0, 2, 0.8)});
        CHECK_NEAR(r.score, 1.0, 1e-9);
        CHECK(!r.bearing_deg.has_value());
        CHECK_NEAR(r.bearing_confidence, 0.0, 1e-9);
    }

    // Missing GPS renormalises the remaining weights instead of diluting.
    {
        rc::JammingDetector d(compass_nodes());
        auto no_gps = uniform(20.0, std::nullopt, std::nullopt, 0.8);
        auto r = d.update(no_gps);
        CHECK(!r.gps_present);
        CHECK_NEAR(r.score, 1.0, 1e-9);
        d.update(no_gps);
        CHECK(d.update(no_gps).level == rc::JammingLevel::Confirmed);
    }

    // Packet loss alone (congestion) stays below Suspected by default, and
    // even with loss/GPS-heavy custom weights it cannot reach Confirmed
    // without noise-floor elevation.
    {
        rc::JammingDetector d(compass_nodes());
        auto loss_only = uniform(0.0, 45.0, 10, 1.0);
        rc::JammingAssessment r;
        for (int i = 0; i < 5; ++i) r = d.update(loss_only);
        CHECK_NEAR(r.score, 0.2, 1e-9);
        CHECK(r.level == rc::JammingLevel::None);

        rc::JammingConfig cfg;
        cfg.weight_noise = 0.0;
        cfg.weight_gps = 0.5;
        cfg.weight_packet_loss = 0.5;
        rc::JammingDetector d2(compass_nodes(), cfg);
        auto no_noise = uniform(0.0, 20.0, 2, 1.0);
        for (int i = 0; i < 5; ++i) r = d2.update(no_noise);
        CHECK_NEAR(r.score, 1.0, 1e-9);
        CHECK(r.instantaneous_level == rc::JammingLevel::Suspected);
        CHECK(r.level == rc::JammingLevel::Suspected);
    }

    // Score is monotonic in noise rise and bounded to [0, 1].
    {
        double previous = -1.0;
        for (double rise : {0.0, 3.0, 9.0, 15.0, 30.0}) {
            rc::JammingDetector d(compass_nodes());
            auto r = d.update(uniform(rise, 45.0, 10, 0.0));
            CHECK(r.score >= 0.0 && r.score <= 1.0);
            CHECK(r.score >= previous);
            previous = r.score;
            if (rise == 9.0) CHECK_NEAR(r.score, 0.25, 1e-9);
        }
    }

    // RSSI is reported as a diagnostic (weakest link), not scored.
    {
        rc::JammingDetector d(compass_nodes());
        auto frame = quiet();
        frame[0].link_rssi_dbm = -70.0;
        frame[1].link_rssi_dbm = -95.0;
        auto r = d.update(frame);
        CHECK(r.weakest_link_rssi_dbm.has_value());
        CHECK_NEAR(*r.weakest_link_rssi_dbm, -95.0, 1e-9);
        CHECK_NEAR(r.score, 0.0, 1e-9);
        CHECK(!d.update(quiet()).weakest_link_rssi_dbm.has_value());
    }

    // reset() forgets level and counters.
    {
        rc::JammingDetector d(compass_nodes());
        d.update(strong());
        d.update(strong());
        CHECK(d.update(strong()).level == rc::JammingLevel::Confirmed);
        d.reset();
        CHECK(d.level() == rc::JammingLevel::None);
        auto r = d.update(quiet());
        CHECK(r.level == rc::JammingLevel::None);
        CHECK(r.consecutive_clear_frames == 0u);
    }

    // Validation: nodes and configuration.
    {
        CHECK(throws_invalid([] { rc::JammingDetector d({}); }));
        CHECK(throws_invalid([] {
            rc::JammingDetector d({{"A", 0.0, 0.0}, {"A", 1.0, 1.0}});
        }));
        CHECK(throws_invalid(
            [] { rc::JammingDetector d({{"", 0.0, 0.0}}); }));
        CHECK(throws_invalid([] {
            rc::JammingDetector d(
                {{"A", std::numeric_limits<double>::quiet_NaN(), 0.0}});
        }));
        CHECK(throws_invalid([] {
            rc::JammingConfig cfg;
            cfg.clear_threshold = 0.40;  // must be < suspected
            rc::JammingDetector d(compass_nodes(), cfg);
        }));
        CHECK(throws_invalid([] {
            rc::JammingConfig cfg;
            cfg.weight_noise = cfg.weight_gps = cfg.weight_packet_loss = 0.0;
            rc::JammingDetector d(compass_nodes(), cfg);
        }));
        // Unbounded finite weights would overflow inf/inf and silently
        // score 0; they are rejected (mirrors the Python bound).
        CHECK(throws_invalid([] {
            rc::JammingConfig cfg;
            cfg.weight_noise = cfg.weight_gps = cfg.weight_packet_loss = 1e308;
            rc::JammingDetector d(compass_nodes(), cfg);
        }));
        CHECK(throws_invalid([] {
            rc::JammingConfig cfg;
            cfg.confirmed_frames = 0;
            rc::JammingDetector d(compass_nodes(), cfg);
        }));
        CHECK(throws_invalid([] {
            rc::JammingConfig cfg;
            cfg.noise_rise_start_db = cfg.noise_rise_full_db;
            rc::JammingDetector d(compass_nodes(), cfg);
        }));
        CHECK(throws_invalid([] {
            rc::JammingConfig cfg;
            cfg.gps_cn0_bad_dbhz = cfg.gps_cn0_good_dbhz;
            rc::JammingDetector d(compass_nodes(), cfg);
        }));
    }

    // Validation: observations (non-finite and out-of-range rejected).
    {
        rc::JammingDetector d(compass_nodes());
        CHECK(throws_invalid([&] { d.update({}); }));
        CHECK(throws_invalid([&] { d.update({obs("ZZ", 0.0)}); }));
        CHECK(throws_invalid(
            [&] { d.update({obs("N", 0.0), obs("N", 0.0)}); }));

        auto bad = quiet();
        bad[0].noise_floor_dbm = std::numeric_limits<double>::quiet_NaN();
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].baseline_dbm = std::numeric_limits<double>::infinity();
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].noise_floor_dbm = 5.0;  // above 0 dBm sanity bound
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].link_packet_loss = 1.01;
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].link_packet_loss = -0.01;
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].gps_cn0_dbhz = 71.0;
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].gps_satellites = 65;
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].gps_satellites = -1;
        CHECK(throws_invalid([&] { d.update(bad); }));
        bad = quiet();
        bad[0].link_rssi_dbm = 5.0;
        CHECK(throws_invalid([&] { d.update(bad); }));

        // Boundary values are accepted.
        auto edge = quiet();
        edge[0].link_packet_loss = 1.0;
        edge[0].gps_cn0_dbhz = 0.0;
        edge[0].gps_satellites = 0;
        edge[1].gps_cn0_dbhz = 70.0;
        edge[1].gps_satellites = 64;
        edge[1].link_rssi_dbm = -200.0;
        CHECK(!throws_invalid([&] { d.update(edge); }));
    }

    if (failures == 0) std::printf("all C++ jamming tests passed\n");
    return failures == 0 ? 0 : 1;
}
