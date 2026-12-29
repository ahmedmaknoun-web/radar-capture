#pragma once

// Radar Capture tracking core (defensive detection / alerting only).
// No targeting, interception, or weapon function exists in this library.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace radar_capture {

enum class Kind { Plane, Drone, Car, Person };
enum class Classification { Friend, Unknown };  // blue / red
enum class Zone { Outside, Detected, Warning, Critical };

struct Config {
    double radar_radius_m = 4000.0;
    double warning_radius_m = 2000.0;
    double critical_radius_m = 500.0;

    // Association / Kalman tuning.
    double gate_distance_m = 100.0;       // base gate; + speed*dt per kind, cap 600 m
    double process_noise = 2.0;           // accel spectral density (m^2/s^3-ish)
    double measurement_noise_m = 15.0;    // 1-sigma position noise, metres
    double initial_velocity_variance = 2500.0;
    std::uint32_t max_missed_frames = 5;  // delete after this many misses
    std::uint32_t confirm_hits = 2;       // hits before a track is "confirmed"

    // Smart floor grid.
    int floor_columns = 12;
    int floor_rows = 8;
    double tile_size_m = 0.5;
    double floor_origin_x_m = -3.0;
    double floor_origin_y_m = -2.0;
    double pressure_threshold = 0.35;

    std::unordered_set<std::string> authorized_shoe_tags{"SHOE-FRIEND-001",
                                                        "SHOE-FRIEND-002"};
};

struct Measurement {
    Kind kind = Kind::Person;
    double x_m = 0.0;
    double y_m = 0.0;
    double altitude_m = 0.0;
    std::optional<std::string> shoe_tag_id;
    std::string source = "simulation";
};

struct TrackState {
    std::uint64_t id = 0;
    Kind kind = Kind::Person;
    double x_m = 0.0, y_m = 0.0;
    double vx_mps = 0.0, vy_mps = 0.0;
    double altitude_m = 0.0;
    double distance_m = 0.0;
    double speed_mps = 0.0;
    double bearing_deg = 0.0;
    double heading_deg = 0.0;
    Classification classification = Classification::Unknown;
    Zone zone = Zone::Outside;
    bool confirmed = false;
    std::uint32_t hits = 0;
    std::uint32_t missed = 0;
    std::optional<std::string> shoe_tag_id;
    std::string source;
};

struct Alert {
    std::string level;  // detected | warning | critical | floor_step
    std::uint64_t track_id = 0;
    Kind kind = Kind::Person;
    Classification classification = Classification::Unknown;
    double distance_m = 0.0;
    double x_m = 0.0, y_m = 0.0;
    std::string message;
};

struct StepEvent {
    std::string tile_id;
    int row = 0, column = 0;
    double x_m = 0.0, y_m = 0.0;
    double pressure = 0.0;
    std::optional<std::string> shoe_tag_id;
    Classification classification = Classification::Unknown;
};

struct FrameResult {
    std::vector<TrackState> tracks;  // inside radar radius only
    std::vector<Alert> alerts;       // alerts raised by this frame
    std::size_t total_tracks = 0;    // including outside-radius tracks
};

const char* to_string(Kind k);
const char* to_string(Classification c);  // "friend" / "unknown"
const char* color_of(Classification c);   // "blue" / "red"
const char* to_string(Zone z);            // outside/detected/warning/critical
std::optional<Kind> kind_from_string(const std::string& s);

class Tracker {
  public:
    explicit Tracker(Config config = {});

    const Config& config() const { return cfg_; }
    double elapsed_seconds() const { return elapsed_; }
    std::size_t track_count() const { return tracks_.size(); }

    Classification classify(const std::optional<std::string>& shoe_tag_id) const;
    Zone zone_for_distance(double distance_m) const;

    // Advance time by dt, associate measurements to predicted tracks
    // (gated nearest-neighbour, globally greedy by distance, same-kind only),
    // Kalman-update matched tracks, spawn tracks for unmatched measurements,
    // and retire tracks missed more than max_missed_frames times.
    FrameResult update(double dt_seconds, const std::vector<Measurement>& measurements);

    // Smart-floor footstep. Returns nullopt for sub-threshold pressure or a
    // position outside the grid. A floor_step alert is queued for drain_alerts().
    std::optional<StepEvent> detect_step(double x_m, double y_m, double pressure,
                                         std::optional<std::string> shoe_tag_id);

    std::vector<Alert> drain_alerts();
    std::vector<TrackState> snapshot_tracks() const;  // inside radius only

  private:
    struct Track {
        std::uint64_t id = 0;
        Kind kind = Kind::Person;
        // Kalman state [x, y, vx, vy] and 4x4 covariance (row-major).
        std::array<double, 4> state{};
        std::array<double, 16> cov{};
        double altitude_m = 0.0;
        std::uint32_t hits = 0;
        std::uint32_t missed = 0;
        Zone last_zone = Zone::Outside;
        bool zone_initialized = false;
        std::optional<std::string> shoe_tag_id;
        std::string source;
    };

    void predict(Track& t, double dt) const;
    void kalman_update(Track& t, double mx, double my) const;
    TrackState describe(const Track& t) const;
    void evaluate_zone(Track& t, std::vector<Alert>& out);

    Config cfg_;
    std::vector<Track> tracks_;
    std::vector<Alert> pending_alerts_;
    std::uint64_t next_id_ = 1;
    double elapsed_ = 0.0;
};

}  // namespace radar_capture
