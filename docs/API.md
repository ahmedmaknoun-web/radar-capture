# Radar Capture V3 — HTTP API

> **Simulation only.** Every track, footstep and RF observation returned
> by this API is scripted/simulated; no real sensor, ADS-B feed or
> hardware is read. Zone radii (4000/2000/500 m) are modeled zones, not
> sensor range, and a track's `shape` is a display icon for its
> already-known type — not shape recognition. See
> [`STATUS.md`](STATUS.md).

Base URL: `http://127.0.0.1:8765` (default). All responses are JSON
unless noted. Errors return `{"error": "..."}` with HTTP 400 (bad
input), 404 (unknown route) or 500 (unexpected; server keeps running).
POST bodies must be JSON objects, max 64 KiB.

## GET

| Route | Description |
|---|---|
| `/` | Interactive GUI (HTML). Also `/app.js`, `/style.css` |
| `/api/health` | `{"status":"ok","version":"3.0","sim_time_s":…}` |
| `/api/state` | Full snapshot (below) |
| `/api/scenarios` | `{"scenarios":[{name,title,description,duration_s,track_count}, …]}` |
| `/api/events` | Filtered events: `?level=&category=&track_id=&q=&limit=` (limit 1–5000, default 200) |
| `/api/events/export` | Download filtered events: `?format=json\|csv` + same filters |

### `/api/state` snapshot

```jsonc
{
  "sim_time_s": 34.0, "playing": true, "speed": 1.0,
  "scenario": {"name": "perimeter_watch", "title": "…", "finished": false},
  "zones_m": {"detected": 4000, "warning": 2000, "critical": 500},
  "counts": {"detected": 7, "friend": 1, "unknown": 6, "floor_steps": 16},
  "tracks": [{
    "track_id": "DRONE-002", "kind": "drone", "shape": "cube",
    "color": "magenta", "classification": "unknown", "zone": "warning",
    "x_m": 1057.0, "y_m": 1057.0, "vx_mps": -42, "vy_mps": -26,
    "altitude_m": 90, "distance_m": 1495.0, "speed_mps": 49.4,
    "heading_deg": 238.2, "bearing_deg": 45.0,
    "shoe_tag_id": null, "source": "RF/camera simulation",
    "trail": [[x, y], …]
  }],
  "tiles": [{"tile_id": "TILE-R00-C00", "row": 0, "column": 0,
             "center_x_m": -2.75, "center_y_m": -1.75, "size_m": 0.5}],
  "recent_steps": [{"tile_id": "TILE-R04-C06", "x_m": 0.25, "y_m": 0.25,
                    "pressure": 0.9, "shoe_tag_id": "SHOE-FRIEND-001",
                    "classification": "friend", "color": "blue",
                    "sim_time_s": 12.0}],
  "jamming": {
    "simulated_source_enabled": true,
    "assessment": {"level": "confirmed", "score": 0.94,
                   "spectrum_score": 1.0, "gps_score": 0.91,
                   "link_score": 0.86, "bearing_deg": 81.4,
                   "bearing_confidence": 0.73,
                   "max_noise_rise_db": 33.39, "mean_noise_rise_db": 26.29,
                   "node_count": 8},
    "rf_nodes": [{"node_id": "RF-00", "x_m": 0, "y_m": 500}]
  },
  "events": [ /* most recent 120, see README event format */ ],
  "event_stats": {"total_in_memory": 38, "last_seq": 38,
                  "corrupt_lines_skipped": 0, "path": "…/logs/events.jsonl"}
}
```

Track `shape`/`color` contract (display icons per known simulated
type — **not** shape recognition; nothing is classified from imagery):
plane = `triangle`/cyan, drone = `cube`/magenta, person = `circle`
(blue friend / red unknown), car = `circle`/orange. Track `source`
values such as `"ADS-B simulation"` name the sensor that would provide
such a track in a real system; the data is simulated.

## POST

| Route | Body | Result |
|---|---|---|
| `/api/control` | `{"action":"play"}` / `{"action":"pause"}` | `{playing, speed, sim_time_s}` |
| `/api/control` | `{"action":"speed","speed":2}` (0.25/0.5/1/2/4/8) | same |
| `/api/control` | `{"action":"step","seconds":1}` (0.05–60) | same |
| `/api/control` | `{"action":"reset"}` | restart current scenario |
| `/api/scenario` | `{"name":"drone_swarm"}` | `{scenario:{…}}`; 400 if unknown |
| `/api/spawn` | `{"kind":"plane"\|"drone"\|"car"\|"person"\|"friend"}` | 201 `{track:{…}}` |
| `/api/step` | `{"x_m":0.25,"y_m":0.25,"pressure":0.9,"shoe_tag_id":"SHOE-FRIEND-001"\|null}` | `{step:{…}\|null}` (null = below threshold / off-grid) |
| `/api/jamming` | `{"enabled":true}` (+ optional `x_m`,`y_m`,`power_dbm`) | `{jamming:{…}}` — simulated source only |
| `/api/tick` | `{"seconds":5}` (0–600) | `{sim_time_s}` — advance headlessly |

Invalid values (wrong types, NaN, out-of-range, unknown names) return
400 with a specific message; state is never half-updated.

## Python API (essentials)

```python
from radar_capture import RadarEngine, SimulationRunner, EventLog

engine = RadarEngine.from_config_file("config.json")
engine.spawn("drone", 2400, 1600, vx_mps=-30, vy_mps=-18, altitude_m=90)
engine.detect_step(0.25, 0.25, pressure=0.9, shoe_tag_id="SHOE-FRIEND-001")
alerts = engine.tick(1.0)          # zone-crossing alerts
snapshot = engine.snapshot()

runner = SimulationRunner(event_log=EventLog("logs/events.jsonl"),
                          scenario_name="perimeter_watch")
snap = runner.tick(1.0)            # engine + jamming + events fused
runner.manual_spawn("car"); runner.manual_jammer(True)
events = runner.event_log.query(level="warning", limit=50)
csv_text = runner.event_log.export_csv(events)
```
