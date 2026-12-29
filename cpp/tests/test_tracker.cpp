// Dependency-free assertions for the C++ tracking core.
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "radar_capture/tracker.hpp"

namespace rc = radar_capture;

static int failures = 0;
#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond)) {                                                  \
            std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);  \
            ++failures;                                                 \
        }                                                               \
    } while (0)

static rc::Measurement meas(rc::Kind kind, double x, double y,
                            const char* tag = nullptr) {
    rc::Measurement m;
    m.kind = kind;
    m.x_m = x;
    m.y_m = y;
    if (tag) m.shoe_tag_id = tag;
    return m;
}

int main() {
    // Zones / exact 4 km boundary (parity with the Python engine).
    {
        rc::Tracker t;
        CHECK(t.zone_for_distance(4000) == rc::Zone::Detected);
        CHECK(t.zone_for_distance(4000.01) == rc::Zone::Outside);
        CHECK(t.zone_for_distance(2000) == rc::Zone::Warning);
        CHECK(t.zone_for_distance(500) == rc::Zone::Critical);
        auto r = t.update(0.0, {meas(rc::Kind::Drone, 4000, 0),
                                meas(rc::Kind::Drone, 4000.01, 0)});
        CHECK(r.tracks.size() == 1);
        CHECK(r.total_tracks == 2);
    }
    // Blue friend / red unknown classification.
    {
        rc::Tracker t;
        auto r = t.update(0.0, {meas(rc::Kind::Person, 100, 0, "SHOE-FRIEND-001"),
                                meas(rc::Kind::Person, -100, 0),
                                meas(rc::Kind::Person, 0, 100, "SHOE-FAKE-999")});
        CHECK(r.tracks.size() == 3);
        int blue = 0, red = 0;
        for (auto& track : r.tracks) {
            if (track.classification == rc::Classification::Friend) ++blue;
            else ++red;
        }
        CHECK(blue == 1 && red == 2);
    }
    // Kalman filter learns velocity and predicts through a missed frame.
    {
        rc::Tracker t;
        rc::FrameResult r;
        for (int i = 0; i < 20; ++i) {
            r = t.update(1.0, {meas(rc::Kind::Car, 3000.0 - 20.0 * i, 0)});
        }
        CHECK(r.tracks.size() == 1);
        CHECK(std::abs(r.tracks[0].vx_mps + 20.0) < 2.0);
        CHECK(std::abs(r.tracks[0].speed_mps - 20.0) < 2.0);
        CHECK(r.tracks[0].confirmed);
        const double x_before = r.tracks[0].x_m;
        r = t.update(1.0, {});  // missed detection: coast on prediction
        CHECK(r.tracks.size() == 1);
        CHECK(r.tracks[0].missed == 1);
        CHECK(r.tracks[0].x_m < x_before - 15.0);
    }
    // Nearest-neighbour association keeps identities when tracks cross paths
    // in parallel lanes; same-kind gating prevents plane/person swaps.
    {
        rc::Tracker t;
        t.update(0.0, {meas(rc::Kind::Drone, 1000, 100),
                       meas(rc::Kind::Drone, 1000, -100)});
        auto r = t.update(1.0, {meas(rc::Kind::Drone, 990, -100),
                                meas(rc::Kind::Drone, 990, 100),
                                meas(rc::Kind::Person, 990, 100)});
        CHECK(r.total_tracks == 3);
        int drones = 0, people = 0;
        for (auto& track : r.tracks) {
            if (track.kind == rc::Kind::Drone) ++drones;
            if (track.kind == rc::Kind::Person) ++people;
        }
        CHECK(drones == 2 && people == 1);
    }
    // Far measurement spawns a new track instead of stealing an existing one;
    // stale tracks retire after max_missed_frames.
    {
        rc::Config cfg;
        cfg.max_missed_frames = 2;
        rc::Tracker t(cfg);
        t.update(0.0, {meas(rc::Kind::Car, 1000, 0)});
        auto r = t.update(1.0, {meas(rc::Kind::Car, -3000, 0)});
        CHECK(r.total_tracks == 2);
        t.update(1.0, {});
        t.update(1.0, {});
        r = t.update(1.0, {});
        CHECK(r.total_tracks == 0);
    }
    // Zone alerts: inward crossings alert once, staying/outward does not spam.
    {
        rc::Tracker t;
        auto r = t.update(0.0, {meas(rc::Kind::Car, 3900, 0)});
        CHECK(r.alerts.size() == 1 && r.alerts[0].level == "detected");
        r = t.update(1.0, {meas(rc::Kind::Car, 3800, 0)});
        CHECK(r.alerts.empty());
        r = t.update(1.0, {meas(rc::Kind::Car, 1900, 0)});  // outside gate: new track
        bool warning = false;
        for (auto& a : r.alerts) warning = warning || a.level == "warning";
        CHECK(warning);
    }
    // Smart floor: coordinates, colours, threshold, half-open edges.
    {
        rc::Tracker t;
        auto friend_step = t.detect_step(-0.75, 0.25, 0.9, "SHOE-FRIEND-001");
        CHECK(friend_step.has_value());
        CHECK(friend_step->classification == rc::Classification::Friend);
        CHECK(friend_step->x_m == -0.75 && friend_step->y_m == 0.25);
        auto unknown_step = t.detect_step(1.25, -0.75, 0.95, std::nullopt);
        CHECK(unknown_step.has_value());
        CHECK(unknown_step->classification == rc::Classification::Unknown);
        CHECK(!t.detect_step(0, 0, 0.1, std::nullopt).has_value());  // noise
        CHECK(!t.detect_step(3.0, 0, 0.9, std::nullopt).has_value());  // edge out
        CHECK(t.detect_step(-3.0, -2.0, 0.9, std::nullopt).has_value());
        auto alerts = t.drain_alerts();
        CHECK(alerts.size() == 3);
        CHECK(alerts[0].level == "floor_step");
    }
    // Invalid configuration is rejected.
    {
        bool threw = false;
        try {
            rc::Config bad;
            bad.warning_radius_m = 99999;
            rc::Tracker t(bad);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        CHECK(threw);
    }
    if (failures == 0) std::printf("all C++ tracker tests passed\n");
    return failures == 0 ? 0 : 1;
}
