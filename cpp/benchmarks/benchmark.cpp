// Synthetic load benchmark: N moving tracks, one measurement each per frame.
// Usage: radar_benchmark [tracks=2000] [frames=200]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "radar_capture/tracker.hpp"

namespace rc = radar_capture;

int main(int argc, char** argv) {
    const int tracks = argc > 1 ? std::atoi(argv[1]) : 2000;
    const int frames = argc > 2 ? std::atoi(argv[2]) : 200;

    struct Body { double x, y, vx, vy; rc::Kind kind; };
    std::vector<Body> bodies;
    bodies.reserve(tracks);
    const rc::Kind kinds[4] = {rc::Kind::Plane, rc::Kind::Drone,
                               rc::Kind::Car, rc::Kind::Person};
    for (int i = 0; i < tracks; ++i) {
        const double angle = i * 2.399963;  // golden angle spread
        const double radius = 300.0 + (i % 3500);
        bodies.push_back({radius * std::cos(angle), radius * std::sin(angle),
                          -5.0 - (i % 40), 3.0 - (i % 17), kinds[i % 4]});
    }

    rc::Tracker tracker;
    std::vector<rc::Measurement> measurements;
    measurements.reserve(tracks);
    const auto start = std::chrono::steady_clock::now();
    std::size_t last_total = 0;
    for (int frame = 0; frame < frames; ++frame) {
        measurements.clear();
        for (auto& b : bodies) {
            b.x += b.vx * 0.1;
            b.y += b.vy * 0.1;
            rc::Measurement m;
            m.kind = b.kind;
            m.x_m = b.x;
            m.y_m = b.y;
            measurements.push_back(m);
        }
        last_total = tracker.update(0.1, measurements).total_tracks;
    }
    const auto end = std::chrono::steady_clock::now();
    const double seconds =
        std::chrono::duration<double>(end - start).count();
    std::printf("tracks=%d frames=%d final_tracks=%zu elapsed=%.3fs "
                "frames_per_sec=%.1f updates_per_sec=%.0f\n",
                tracks, frames, last_total, seconds, frames / seconds,
                tracks * static_cast<double>(frames) / seconds);
    return 0;
}
