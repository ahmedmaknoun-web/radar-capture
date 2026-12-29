#include "radar_capture/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace radar_capture {
namespace {

constexpr double kPi = 3.14159265358979323846;

double bearing_deg(double x, double y) {
    double deg = std::atan2(x, y) * 180.0 / kPi;
    if (deg < 0.0) deg += 360.0;
    return deg;
}

int zone_rank(Zone z) {
    switch (z) {
        case Zone::Outside: return 0;
        case Zone::Detected: return 1;
        case Zone::Warning: return 2;
        case Zone::Critical: return 3;
    }
    return 0;
}

std::int64_t cell_key(std::int64_t cx, std::int64_t cy) {
    // Mix two cell coordinates into one hashable key. Cell indices stay small
    // for any realistic gate/radius, so a bijective-ish packing is fine.
    return (cx + 1000003LL) * 2000033LL + (cy + 1000003LL);
}

}  // namespace

const char* to_string(Kind k) {
    switch (k) {
        case Kind::Plane: return "plane";
        case Kind::Drone: return "drone";
        case Kind::Car: return "car";
        case Kind::Person: return "person";
    }
    return "person";
}

const char* to_string(Classification c) {
    return c == Classification::Friend ? "friend" : "unknown";
}

const char* color_of(Classification c) {
    return c == Classification::Friend ? "blue" : "red";
}

const char* to_string(Zone z) {
    switch (z) {
        case Zone::Outside: return "outside";
        case Zone::Detected: return "detected";
        case Zone::Warning: return "warning";
        case Zone::Critical: return "critical";
    }
    return "outside";
}

std::optional<Kind> kind_from_string(const std::string& s) {
    if (s == "plane") return Kind::Plane;
    if (s == "drone") return Kind::Drone;
    if (s == "car") return Kind::Car;
    if (s == "person") return Kind::Person;
    return std::nullopt;
}

Tracker::Tracker(Config config) : cfg_(std::move(config)) {
    if (!(0.0 < cfg_.critical_radius_m &&
          cfg_.critical_radius_m < cfg_.warning_radius_m &&
          cfg_.warning_radius_m < cfg_.radar_radius_m)) {
        throw std::invalid_argument(
            "alert radii must satisfy 0 < critical < warning < radar");
    }
    const double numeric[] = {cfg_.radar_radius_m, cfg_.warning_radius_m,
                              cfg_.critical_radius_m, cfg_.gate_distance_m,
                              cfg_.process_noise, cfg_.measurement_noise_m,
                              cfg_.initial_velocity_variance, cfg_.tile_size_m,
                              cfg_.floor_origin_x_m, cfg_.floor_origin_y_m,
                              cfg_.pressure_threshold};
    for (double v : numeric) {
        if (!std::isfinite(v)) {
            throw std::invalid_argument("config values must be finite");
        }
    }
    if (cfg_.gate_distance_m <= 0.0 || cfg_.measurement_noise_m <= 0.0 ||
        cfg_.process_noise < 0.0 || cfg_.initial_velocity_variance < 0.0 ||
        cfg_.pressure_threshold < 0.0 || cfg_.tile_size_m <= 0.0 ||
        cfg_.floor_columns <= 0 || cfg_.floor_rows <= 0) {
        throw std::invalid_argument("gate/noise/tile/grid values must be positive");
    }
}

Classification Tracker::classify(
    const std::optional<std::string>& shoe_tag_id) const {
    // Blue/friend is a person identity: only a person carrying an authorized
    // shoe tag classifies friend. (Kind is checked by callers via classify
    // overload below through describe/evaluate paths.)
    if (shoe_tag_id && cfg_.authorized_shoe_tags.count(*shoe_tag_id)) {
        return Classification::Friend;
    }
    return Classification::Unknown;
}

Zone Tracker::zone_for_distance(double distance_m) const {
    if (!std::isfinite(distance_m) || distance_m > cfg_.radar_radius_m)
        return Zone::Outside;
    if (distance_m <= cfg_.critical_radius_m) return Zone::Critical;
    if (distance_m <= cfg_.warning_radius_m) return Zone::Warning;
    return Zone::Detected;
}

void Tracker::predict(Track& t, double dt) const {
    if (dt == 0.0) return;
    auto& s = t.state;
    s[0] += s[2] * dt;
    s[1] += s[3] * dt;
    // P = F P F^T + Q with F = [[1,0,dt,0],[0,1,0,dt],[0,0,1,0],[0,0,0,1]]
    // and continuous white-noise acceleration Q. Written as explicit 4x4
    // products: small, branch-free, and obviously correct.
    const double f[4][4] = {{1, 0, dt, 0}, {0, 1, 0, dt}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    double fp[4][4] = {};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k) fp[i][j] += f[i][k] * t.cov[k * 4 + j];
    const double dt2 = dt * dt, q = cfg_.process_noise;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            double v = 0.0;
            for (int k = 0; k < 4; ++k) v += fp[i][k] * f[j][k];
            t.cov[i * 4 + j] = v;
        }
    t.cov[0] += q * dt2 * dt2 / 4.0;
    t.cov[2] += q * dt2 * dt / 2.0;
    t.cov[8] += q * dt2 * dt / 2.0;
    t.cov[10] += q * dt2;
    t.cov[5] += q * dt2 * dt2 / 4.0;
    t.cov[7] += q * dt2 * dt / 2.0;
    t.cov[13] += q * dt2 * dt / 2.0;
    t.cov[15] += q * dt2;
}

void Tracker::kalman_update(Track& t, double mx, double my) const {
    // Position-only measurement, H picks state[0], state[1]; R = sigma^2 I.
    const double r = cfg_.measurement_noise_m * cfg_.measurement_noise_m;
    auto& p = t.cov;
    // S = H P H^T + R (2x2), invert analytically.
    const double s00 = p[0] + r, s01 = p[1], s10 = p[4], s11 = p[5] + r;
    const double det = s00 * s11 - s01 * s10;
    if (std::abs(det) < 1e-12) return;
    const double i00 = s11 / det, i01 = -s01 / det;
    const double i10 = -s10 / det, i11 = s00 / det;
    // K = P H^T S^-1 (4x2).
    double k[4][2];
    for (int row = 0; row < 4; ++row) {
        k[row][0] = p[row * 4 + 0] * i00 + p[row * 4 + 1] * i10;
        k[row][1] = p[row * 4 + 0] * i01 + p[row * 4 + 1] * i11;
    }
    const double innov_x = mx - t.state[0];
    const double innov_y = my - t.state[1];
    for (int row = 0; row < 4; ++row) {
        t.state[row] += k[row][0] * innov_x + k[row][1] * innov_y;
    }
    // P = (I - K H) P, using the pre-update first two rows.
    const double row0[4] = {p[0], p[1], p[2], p[3]};
    const double row1[4] = {p[4], p[5], p[6], p[7]};
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            p[row * 4 + col] -= k[row][0] * row0[col] + k[row][1] * row1[col];
        }
    }
    // Re-symmetrise against floating-point drift.
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            const double v = 0.5 * (p[i * 4 + j] + p[j * 4 + i]);
            p[i * 4 + j] = p[j * 4 + i] = v;
        }
    }
}

TrackState Tracker::describe(const Track& t) const {
    TrackState out;
    out.id = t.id;
    out.kind = t.kind;
    out.x_m = t.state[0];
    out.y_m = t.state[1];
    out.vx_mps = t.state[2];
    out.vy_mps = t.state[3];
    out.altitude_m = t.altitude_m;
    out.distance_m = std::hypot(out.x_m, out.y_m);
    out.speed_mps = std::hypot(out.vx_mps, out.vy_mps);
    out.bearing_deg = bearing_deg(out.x_m, out.y_m);
    out.heading_deg =
        out.speed_mps == 0.0 ? 0.0 : bearing_deg(out.vx_mps, out.vy_mps);
    out.classification = t.kind == Kind::Person ? classify(t.shoe_tag_id)
                                                : Classification::Unknown;
    out.zone = zone_for_distance(out.distance_m);
    out.confirmed = t.hits >= cfg_.confirm_hits;
    out.hits = t.hits;
    out.missed = t.missed;
    out.shoe_tag_id = t.shoe_tag_id;
    out.source = t.source;
    return out;
}

void Tracker::evaluate_zone(Track& t, std::vector<Alert>& out) {
    const double distance = std::hypot(t.state[0], t.state[1]);
    const Zone zone = zone_for_distance(distance);
    const bool first = !t.zone_initialized;
    const Zone previous = t.last_zone;
    // Hysteresis: forget an inner zone only after moving 30 m back beyond
    // its boundary, so boundary jitter cannot re-alert repeatedly.
    constexpr double kHysteresisM = 30.0;
    Zone remembered = zone;
    if (!first && zone_rank(zone) < zone_rank(previous)) {
        const double boundary = previous == Zone::Critical
                                    ? cfg_.critical_radius_m
                                    : previous == Zone::Warning
                                          ? cfg_.warning_radius_m
                                          : cfg_.radar_radius_m;
        if (distance <= boundary + kHysteresisM) remembered = previous;
    }
    t.last_zone = remembered;
    t.zone_initialized = true;
    if (zone == Zone::Outside) return;
    // Alert on first observation inside, entering the radius, or crossing
    // inward. Never spam while staying in a zone or moving outward.
    if (!first && zone_rank(zone) <= zone_rank(previous)) return;
    const Classification cls = t.kind == Kind::Person
                                   ? classify(t.shoe_tag_id)
                                   : Classification::Unknown;
    Alert alert;
    alert.level = to_string(zone);
    alert.track_id = t.id;
    alert.kind = t.kind;
    alert.classification = cls;
    alert.distance_m = distance;
    alert.x_m = t.state[0];
    alert.y_m = t.state[1];
    alert.message = std::string(cls == Classification::Friend ? "Friend" : "Unknown") +
                    " " + to_string(t.kind) + " #" + std::to_string(t.id) +
                    " at " + std::to_string(static_cast<long long>(std::llround(distance))) +
                    " m (" + alert.level + " zone)";
    out.push_back(std::move(alert));
}

FrameResult Tracker::update(double dt_seconds,
                            const std::vector<Measurement>& measurements) {
    if (!std::isfinite(dt_seconds) || dt_seconds < 0.0)
        throw std::invalid_argument("dt_seconds must be finite and >= 0");
    for (const auto& m : measurements) {
        if (!std::isfinite(m.x_m) || !std::isfinite(m.y_m) ||
            !std::isfinite(m.altitude_m)) {
            throw std::invalid_argument("measurement coordinates must be finite");
        }
    }
    elapsed_ += dt_seconds;
    for (auto& t : tracks_) predict(t, dt_seconds);

    // Spatial grid over predicted tracks (cell = gate) so candidate
    // generation stays near-linear instead of O(tracks x measurements).
    // Gate scales with dt and per-kind speed so fast planes and longer
    // frame gaps still associate, capped to limit identity stealing.
    auto gate_for = [&](Kind kind) {
        const double speed = kind == Kind::Plane ? 300.0
                             : kind == Kind::Person ? 5.0
                                                    : 60.0;
        return std::min(600.0, cfg_.gate_distance_m +
                                   speed * std::min(dt_seconds, 2.0));
    };
    const double gate = gate_for(Kind::Plane);  // grid cell = max gate
    std::unordered_map<std::int64_t, std::vector<std::size_t>> grid;
    grid.reserve(tracks_.size() * 2 + 1);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
        const auto cx = static_cast<std::int64_t>(std::floor(tracks_[i].state[0] / gate));
        const auto cy = static_cast<std::int64_t>(std::floor(tracks_[i].state[1] / gate));
        grid[cell_key(cx, cy)].push_back(i);
    }

    struct Candidate { double dist2; std::size_t track; std::size_t meas; };
    std::vector<Candidate> candidates;
    candidates.reserve(measurements.size() * 2);
    for (std::size_t m = 0; m < measurements.size(); ++m) {
        const auto& meas = measurements[m];
        const auto cx = static_cast<std::int64_t>(std::floor(meas.x_m / gate));
        const auto cy = static_cast<std::int64_t>(std::floor(meas.y_m / gate));
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                auto it = grid.find(cell_key(cx + dx, cy + dy));
                if (it == grid.end()) continue;
                for (std::size_t ti : it->second) {
                    if (tracks_[ti].kind != meas.kind) continue;
                    // Conflicting shoe tags are different people: never merge.
                    if (tracks_[ti].shoe_tag_id && meas.shoe_tag_id &&
                        *tracks_[ti].shoe_tag_id != *meas.shoe_tag_id) {
                        continue;
                    }
                    const double ddx = tracks_[ti].state[0] - meas.x_m;
                    const double ddy = tracks_[ti].state[1] - meas.y_m;
                    const double dist2 = ddx * ddx + ddy * ddy;
                    const double kind_gate = gate_for(meas.kind);
                    if (dist2 <= kind_gate * kind_gate)
                        candidates.push_back({dist2, ti, m});
                }
            }
        }
    }
    // Globally greedy nearest-neighbour: closest pair wins first.
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) { return a.dist2 < b.dist2; });

    std::vector<char> track_taken(tracks_.size(), 0);
    std::vector<char> meas_taken(measurements.size(), 0);
    for (const auto& c : candidates) {
        if (track_taken[c.track] || meas_taken[c.meas]) continue;
        track_taken[c.track] = 1;
        meas_taken[c.meas] = 1;
        Track& t = tracks_[c.track];
        const Measurement& meas = measurements[c.meas];
        kalman_update(t, meas.x_m, meas.y_m);
        t.altitude_m = meas.altitude_m;
        // Blue requires a fresh authorized tag this frame; a missing tag
        // downgrades to unknown/red instead of inheriting friend status.
        t.shoe_tag_id = meas.shoe_tag_id;
        t.source = meas.source;
        t.hits += 1;
        t.missed = 0;
    }

    // Age unmatched tracks; retire after max_missed_frames.
    std::vector<Track> survivors;
    survivors.reserve(tracks_.size() + measurements.size());
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
        if (!track_taken[i]) tracks_[i].missed += 1;
        if (tracks_[i].missed <= cfg_.max_missed_frames) {
            survivors.push_back(std::move(tracks_[i]));
        }
    }
    tracks_ = std::move(survivors);

    // Spawn tracks for unmatched measurements.
    const double pos_var = cfg_.measurement_noise_m * cfg_.measurement_noise_m;
    for (std::size_t m = 0; m < measurements.size(); ++m) {
        if (meas_taken[m]) continue;
        const Measurement& meas = measurements[m];
        Track t;
        t.id = next_id_++;
        t.kind = meas.kind;
        t.state = {meas.x_m, meas.y_m, 0.0, 0.0};
        t.cov.fill(0.0);
        t.cov[0] = pos_var;
        t.cov[5] = pos_var;
        t.cov[10] = cfg_.initial_velocity_variance;
        t.cov[15] = cfg_.initial_velocity_variance;
        t.altitude_m = meas.altitude_m;
        t.hits = 1;
        t.missed = 0;
        t.shoe_tag_id = meas.shoe_tag_id;
        t.source = meas.source;
        tracks_.push_back(std::move(t));
    }

    FrameResult result;
    result.alerts = drain_alerts();
    for (auto& t : tracks_) evaluate_zone(t, result.alerts);
    result.total_tracks = tracks_.size();
    result.tracks = snapshot_tracks();
    return result;
}

std::optional<StepEvent> Tracker::detect_step(
    double x_m, double y_m, double pressure,
    std::optional<std::string> shoe_tag_id) {
    if (!std::isfinite(x_m) || !std::isfinite(y_m) ||
        !std::isfinite(pressure) || pressure < cfg_.pressure_threshold) {
        return std::nullopt;
    }
    // O(1) grid lookup; half-open tiles match the Python engine exactly:
    // [origin, origin + columns*tile) x [origin, origin + rows*tile).
    const double rel_x = x_m - cfg_.floor_origin_x_m;
    const double rel_y = y_m - cfg_.floor_origin_y_m;
    if (rel_x < 0.0 || rel_y < 0.0 ||
        rel_x >= cfg_.floor_columns * cfg_.tile_size_m ||
        rel_y >= cfg_.floor_rows * cfg_.tile_size_m) {
        return std::nullopt;
    }
    const int column = static_cast<int>(rel_x / cfg_.tile_size_m);
    const int row = static_cast<int>(rel_y / cfg_.tile_size_m);
    if (column >= cfg_.floor_columns || row >= cfg_.floor_rows) return std::nullopt;

    StepEvent event;
    event.row = row;
    event.column = column;
    event.x_m = cfg_.floor_origin_x_m + (column + 0.5) * cfg_.tile_size_m;
    event.y_m = cfg_.floor_origin_y_m + (row + 0.5) * cfg_.tile_size_m;
    event.pressure = pressure;
    event.shoe_tag_id = shoe_tag_id;
    event.classification = classify(shoe_tag_id);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "TILE-R%02d-C%02d", row, column);
    event.tile_id = buf;

    Alert alert;
    alert.level = "floor_step";
    alert.kind = Kind::Person;
    alert.classification = event.classification;
    alert.distance_m = std::hypot(event.x_m, event.y_m);
    alert.x_m = event.x_m;
    alert.y_m = event.y_m;
    alert.message = std::string(event.classification == Classification::Friend
                                    ? "Friend"
                                    : "Unknown") +
                    " footstep on " + event.tile_id;
    pending_alerts_.push_back(std::move(alert));
    return event;
}

std::vector<Alert> Tracker::drain_alerts() {
    std::vector<Alert> out;
    out.swap(pending_alerts_);
    return out;
}

std::vector<TrackState> Tracker::snapshot_tracks() const {
    std::vector<TrackState> out;
    out.reserve(tracks_.size());
    for (const auto& t : tracks_) {
        TrackState state = describe(t);
        if (state.zone != Zone::Outside) out.push_back(std::move(state));
    }
    return out;
}

}  // namespace radar_capture
