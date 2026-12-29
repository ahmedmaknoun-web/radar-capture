// radar_core_cli: line protocol in, one JSON object per command out.
//
// Commands (stdin, one per line):
//   CONFIG <radar> <warning> <critical> <cols> <rows> <tile> <ox> <oy> <pressure>
//   TAG <shoe_tag_id>                      authorize a shoe tag (before FRAME)
//   STEP <x> <y> <pressure> <tag|->        smart-floor footstep -> JSON
//   FRAME <dt> <count>                     followed by <count> lines:
//     M <kind> <x> <y> <altitude> <tag|-> <source...>
//   QUIT
// Defensive detection/alerting only; no targeting or weapon function.

#include <cmath>
#include <cstdio>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "radar_capture/tracker.hpp"

namespace rc = radar_capture;

namespace {

std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 2);
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out += c;
                }
        }
    }
    return out;
}

std::string num(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4f", v);
    return buf;
}

std::string track_json(const rc::TrackState& t) {
    std::ostringstream os;
    os << "{\"track_id\":" << t.id << ",\"kind\":\"" << rc::to_string(t.kind)
       << "\",\"x_m\":" << num(t.x_m) << ",\"y_m\":" << num(t.y_m)
       << ",\"vx_mps\":" << num(t.vx_mps) << ",\"vy_mps\":" << num(t.vy_mps)
       << ",\"altitude_m\":" << num(t.altitude_m)
       << ",\"distance_m\":" << num(t.distance_m)
       << ",\"speed_mps\":" << num(t.speed_mps)
       << ",\"bearing_deg\":" << num(t.bearing_deg)
       << ",\"heading_deg\":" << num(t.heading_deg)
       << ",\"classification\":\"" << rc::to_string(t.classification)
       << "\",\"color\":\"" << rc::color_of(t.classification)
       << "\",\"zone\":\"" << rc::to_string(t.zone)
       << "\",\"confirmed\":" << (t.confirmed ? "true" : "false")
       << ",\"hits\":" << t.hits << ",\"missed\":" << t.missed
       << ",\"shoe_tag_id\":";
    if (t.shoe_tag_id) os << '"' << json_escape(*t.shoe_tag_id) << '"';
    else os << "null";
    os << ",\"source\":\"" << json_escape(t.source) << "\"}";
    return os.str();
}

std::string alert_json(const rc::Alert& a) {
    std::ostringstream os;
    os << "{\"level\":\"" << a.level << "\",\"track_id\":" << a.track_id
       << ",\"kind\":\"" << rc::to_string(a.kind)
       << "\",\"classification\":\"" << rc::to_string(a.classification)
       << "\",\"color\":\"" << rc::color_of(a.classification)
       << "\",\"distance_m\":" << num(a.distance_m)
       << ",\"x_m\":" << num(a.x_m) << ",\"y_m\":" << num(a.y_m)
       << ",\"message\":\"" << json_escape(a.message) << "\"}";
    return os.str();
}

template <typename T, typename F>
std::string json_array(const std::vector<T>& items, F&& fmt) {
    std::string out = "[";
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (i) out += ",";
        out += fmt(items[i]);
    }
    out += "]";
    return out;
}

}  // namespace

int main() {
    rc::Config config;
    // Start with no authorized tags; the bridge sends TAG lines explicitly so
    // config.json stays the single source of truth.
    config.authorized_shoe_tags.clear();
    std::vector<std::string> pending_tags;
    rc::Config pending_config;
    bool tracker_started = false;
    rc::Tracker tracker(config);

    auto ensure_tracker = [&]() {
        if (tracker_started) return;
        rc::Config cfg = pending_config;
        cfg.authorized_shoe_tags.clear();
        for (const auto& tag : pending_tags) cfg.authorized_shoe_tags.insert(tag);
        tracker = rc::Tracker(cfg);
        tracker_started = true;
    };

    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream in(line);
        std::string cmd;
        if (!(in >> cmd)) continue;
        if (cmd == "QUIT") break;
        if (cmd == "CONFIG") {
            double radar, warning, critical, tile, ox, oy, pressure;
            int cols, rows;
            if (tracker_started ||
                !(in >> radar >> warning >> critical >> cols >> rows >> tile >>
                  ox >> oy >> pressure)) {
                std::cout << "{\"error\":\"bad CONFIG\"}\n" << std::flush;
                continue;
            }
            pending_config.radar_radius_m = radar;
            pending_config.warning_radius_m = warning;
            pending_config.critical_radius_m = critical;
            pending_config.floor_columns = cols;
            pending_config.floor_rows = rows;
            pending_config.tile_size_m = tile;
            pending_config.floor_origin_x_m = ox;
            pending_config.floor_origin_y_m = oy;
            pending_config.pressure_threshold = pressure;
            try {
                rc::Tracker probe(pending_config);
                (void)probe;
            } catch (const std::exception&) {
                std::cout << "{\"error\":\"invalid CONFIG\"}\n" << std::flush;
                continue;
            }
            std::cout << "{\"ok\":true}\n" << std::flush;
        } else if (cmd == "TAG") {
            std::string tag;
            if (!(in >> tag) || tracker_started) {
                std::cout << "{\"error\":\"TAG must precede first FRAME/STEP\"}"
                          << "\n" << std::flush;
                continue;
            }
            pending_tags.push_back(tag);
            std::cout << "{\"ok\":true}\n" << std::flush;
        } else if (cmd == "STEP") {
            ensure_tracker();
            double x = 0, y = 0, pressure = 0;
            std::string tag;
            if (!(in >> x >> y >> pressure >> tag) ||
                !std::isfinite(x) || !std::isfinite(y) ||
                !std::isfinite(pressure)) {
                std::cout << "{\"error\":\"bad STEP\"}\n" << std::flush;
                continue;
            }
            auto event = tracker.detect_step(
                x, y, pressure,
                tag == "-" || tag.empty()
                    ? std::nullopt
                    : std::optional<std::string>(tag));
            if (!event) {
                std::cout << "{\"step\":null}\n" << std::flush;
            } else {
                std::cout << "{\"step\":{\"tile_id\":\"" << event->tile_id
                          << "\",\"row\":" << event->row
                          << ",\"column\":" << event->column
                          << ",\"x_m\":" << num(event->x_m)
                          << ",\"y_m\":" << num(event->y_m)
                          << ",\"pressure\":" << num(event->pressure)
                          << ",\"classification\":\""
                          << rc::to_string(event->classification)
                          << "\",\"color\":\""
                          << rc::color_of(event->classification)
                          << "\"}}\n" << std::flush;
            }
        } else if (cmd == "FRAME") {
            ensure_tracker();
            double dt = 0;
            long long count_ll = -1;
            if (!(in >> dt >> count_ll) || !std::isfinite(dt) || dt < 0 ||
                count_ll < 0 || count_ll > 100000) {
                std::cout << "{\"error\":\"bad FRAME\"}\n" << std::flush;
                continue;
            }
            const std::size_t count = static_cast<std::size_t>(count_ll);
            std::vector<rc::Measurement> measurements;
            measurements.reserve(count);
            for (std::size_t i = 0; i < count; ++i) {
                std::string mline;
                if (!std::getline(std::cin, mline)) break;
                std::istringstream min(mline);
                std::string tag_marker, kind, shoe_tag;
                rc::Measurement meas;
                auto parsed = rc::kind_from_string(kind);
                if (!(min >> tag_marker >> kind >> meas.x_m >> meas.y_m >>
                      meas.altitude_m >> shoe_tag) ||
                    tag_marker != "M" ||
                    !(parsed = rc::kind_from_string(kind)).has_value() ||
                    !std::isfinite(meas.x_m) || !std::isfinite(meas.y_m) ||
                    !std::isfinite(meas.altitude_m)) {
                    measurements.clear();
                    break;
                }
                meas.kind = *parsed;
                if (shoe_tag != "-" && !shoe_tag.empty()) {
                    meas.shoe_tag_id = shoe_tag;
                }
                std::string source, word;
                while (min >> word) {
                    if (!source.empty()) source += " ";
                    source += word;
                }
                meas.source = source.empty() ? "simulation" : source;
                measurements.push_back(std::move(meas));
            }
            if (measurements.size() != count) {
                std::cout << "{\"error\":\"bad measurement line\"}\n"
                          << std::flush;
                continue;
            }
            rc::FrameResult result;
            try {
                result = tracker.update(dt, measurements);
            } catch (const std::exception&) {
                std::cout << "{\"error\":\"update rejected\"}\n" << std::flush;
                continue;
            }
            std::cout << "{\"elapsed_seconds\":" << num(tracker.elapsed_seconds())
                      << ",\"total_tracks\":" << result.total_tracks
                      << ",\"tracks\":"
                      << json_array(result.tracks, track_json)
                      << ",\"alerts\":"
                      << json_array(result.alerts, alert_json)
                      << "}\n" << std::flush;
        } else {
            std::cout << "{\"error\":\"unknown command\"}\n" << std::flush;
        }
    }
    return 0;
}
