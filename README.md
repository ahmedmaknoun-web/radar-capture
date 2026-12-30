# Radar Capture V3

**Project:** https://github.com/ahmedmaknoun-web/radar-capture

A defensive perimeter-alerting **simulation** in **Python + C++17**,
built around one idea: a protected building watches a modeled 4 km
area for planes, drones and cars, while sensor-floor tiles and a shoe
"Capture" tag tell friends (blue) from unknown people (red).

## Honest status — read this first

**This is a simulation only.** It does not detect real aircraft, drones,
vehicles or people, and it is not a working 4 km detection system.
There is **no real ADS-B feed and no sensor hardware** connected or
implemented yet. Everything shown on the canvas comes from scripted /
simulated tracks created by the scenario scripts (or by manual GUI
spawns). Full detail: [`docs/STATUS.md`](docs/STATUS.md).

| Status | What it means here | Examples |
|---|---|---|
| ✅ Implemented | Real, working, tested software logic | Zone/alert logic over modeled radii; track model, trails, heading/bearing; friend/unknown classification from a configured shoe-tag list; smart-floor tile *software model*; jamming-scoring logic (noise/GPS/link fusion, debounce/hysteresis, bearing estimate); C++17 Kalman tracking core + Python bridge; interactive GUI; persistent JSONL event log with filter + JSON/CSV export; six deterministic scenarios; input validation |
| 🎞 Simulation | Fabricated inputs that exercise the logic above — not measurements | All tracks: scripted/simulated aircraft, drone, vehicle and person movement (fixed velocities, timed spawns/course changes); footsteps fed to the floor model; the RF "jammer" and the passive node observations it produces (path-loss model, nothing transmitted); track `source` labels such as "ADS-B simulation" |
| 💡 Idea — not implemented | Design intent only; no code, no hardware | Real ADS-B / RF / camera / ground-radar sensor feeds; physical smart-floor tiles and shoe-tag (BLE) hardware; a real 4 km sensing range; map tiles / GPS coordinates, multi-site fusion, user accounts |

Four points that are easy to misread, stated plainly:

- **"4 km" is modeled zones, not real sensor range.** 4000 / 2000 / 500 m
  are radii drawn on the canvas and used by the alert logic. Nothing
  senses anything at 4 km — or at any distance.
- **Shapes are icons per known type, not shape recognition.** The
  simulation already knows each track's type because it created it, and
  draws a fixed icon for that type (plane = triangle, drone = cube,
  person = circle, vehicle = orange circle). There is no camera, image
  processing, or classifier recognizing shapes.
- **Jamming detection runs on passive simulated observations.** The
  scoring logic is real software, but its inputs (noise-floor rise, GPS
  quality, link loss at 8 modeled RF nodes) are fabricated by the
  scenario. No receiver is read and nothing is transmitted or jammed.
- **No real ADS-B / hardware yet.** The fusion/alerting core takes
  track-shaped inputs, so it *could* accept a real ADS-B feed in the
  future (see "Roadmap to real data" below) — that ingestion is design
  only and is **not implemented**.

Defensive perimeter alerting **simulation**: a protected building at
the centre, three modeled alert zones (**4000 m / 2000 m / 500 m**),
simulated aircraft, drones, vehicles and people moving on a radar-style
canvas, a modeled sensor floor that records simulated footsteps, shoe
"Capture" tags (configured IDs) that mark friends blue while unknown
people stay red, and receive-only RF jamming *scoring* over simulated
passive observations, with an estimated interference bearing.

> **Simulation only.** No radar energy is transmitted, no real sensor is
> read, and nothing is jammed or targeted. The "jammer" in scenarios
> only fabricates the observations passive receivers *would* report so
> the defensive detector logic can be exercised without hardware. A real
> 4 km system would need layered real sensors (ADS-B, RF drone
> detection, cameras, ground radar) feeding the same fusion core —
> none of that sensing exists in this project today.

![Radar Capture V3 preview](preview.png)

▶ Demo video: [`demo.mp4`](demo.mp4) (12 s, rendered from the simulation state — simulated tracks, not real detections)

## Quick start

Requirements: Python 3.10+ (standard library only for the GUI).
Optional: a C++17 compiler + CMake for the tracking core, Pillow +
ffmpeg to re-render the preview/video.

```bash
# Interactive GUI (local web canvas) -> http://127.0.0.1:8765
python3 run_gui.py
python3 run_gui.py --scenario rf_jamming_incident --port 9000
python3 run_gui.py --no-event-log          # events in memory only

# Headless demos (JSON on stdout)
python3 run_demo.py --list-scenarios
python3 run_demo.py --scenario perimeter_watch --seconds 45
python3 run_demo.py --jamming              # RF jamming detection demo
python3 run_demo.py --cpp                  # same demo via the C++17 core
python3 run_demo.py                        # original Python engine demo

# Tests
python3 -m unittest discover -s tests -v
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build && ctest --test-dir cpp/build --output-on-failure

# Re-render preview.png + demo.mp4 from the simulation
python3 -m radar_capture.render
```

## The GUI

Open <http://127.0.0.1:8765> after `python3 run_gui.py`:

- **Radar-style canvas** — sweep, bearing spokes, labelled modeled
  4000/2000/500 m zones, simulated track trails, modeled RF node ring,
  jamming bearing wedge.
  **Click any track** (or its table row) for full details: distance,
  zone, position, altitude, speed, heading/bearing, source, shoe tag.
- **Icons (not shape recognition)** — each simulated track is drawn
  with a fixed icon for its already-known type: aircraft = cyan
  **triangle** (nose = heading), drone = magenta **cube**, person =
  **circle** (blue friend with an authorized shoe tag, red unknown),
  vehicle = **orange circle** with an orange ring. Nothing is
  recognized from imagery; the type comes from the scenario script.
- **Controls** — play/pause, step +1 s, reset, speed
  (0.25×–8×), scenario picker, manual spawn buttons (plane / drone /
  car / friend / unknown), random floor step, RF interference toggle.
- **Smart floor panel** — the modeled 12×8 sensor-tile grid; simulated footsteps light
  tiles blue (tagged) or red (unknown) and fade with age.
- **RF jamming panel** — level (none/suspected/confirmed) scored from
  simulated passive observations, score meter,
  spectrum/GPS/link sub-scores, noise-floor rise, bearing + confidence.
- **Event / alert log panel** — filter by level, category or text;
  export the filtered view as **JSON or CSV**. Events also persist to
  `logs/events.jsonl` across restarts (see below).

The GUI is a local canvas served by the Python standard library —
no build step, no CDN, works fully offline. It is a local display for
the Python/C++ simulation, not a hosted web product. It binds to
`127.0.0.1` by default.

## Scenarios

Six deterministic, timed scripts (simulated spawns, course changes,
floor walks, simulated interference on/off). All tracks in every
scenario are scripted; none come from a sensor. Pick one in the GUI or with `--scenario`:

| Scenario | What happens |
|---|---|
| `perimeter_watch` (default) | Airliner, two drones, two cars, tagged friend, unknown person, floor footsteps, then RF interference east |
| `drone_swarm` | Six drones converge from the north-east and split at 2 km; weak interference flickers |
| `airport_approach` | Three aircraft on approach lanes, service car, tagged ground staff |
| `night_intrusion` | Two unknown people + low drone close in; untagged footsteps on the floor |
| `vehicle_convoy` | Four-car convoy, escorting drone, airliner overhead |
| `rf_jamming_incident` | Interference ramps up NE: suspected → confirmed → clears |

## Event / alert log

Every spawn, zone crossing, footstep, jamming change, scenario and
control action is recorded as an event:

```json
{"seq": 14, "timestamp": "2026-12-16T11:54:54.654+00:00", "sim_time_s": 2.0,
 "level": "floor_step", "category": "floor",
 "message": "Friend footstep on TILE-R04-C06 at (0.25, 0.25) m",
 "track_id": null, "kind": "person", "classification": "friend",
 "distance_m": 0.35}
```

- Persisted as **JSON Lines** (`logs/events.jsonl` by default,
  `--event-log PATH` to change, `--no-event-log` to disable), appended
  thread-safely, rotated at 10 MB (`events.jsonl.1`).
- Corrupt lines are skipped and counted on load — one bad line never
  loses the log. Logging failures (disk full, read-only) never crash
  the simulation.
- Query/filter by level (`info/detected/warning/critical/floor_step/error`),
  category (`system/track/zone/floor/jamming/scenario/control`),
  track id or text, via the GUI, `GET /api/events`, or in Python.
- Export filtered events as JSON or CSV from the GUI or
  `GET /api/events/export?format=json|csv`.

## Implemented vs simulated vs idea

The canonical table is at the top of this README ("Honest status") and,
in more detail, in [`docs/STATUS.md`](docs/STATUS.md). In short:
✅ the alerting/fusion logic, GUI, event log, scenarios, validation and
C++17 core are implemented and tested; 🎞 every track, footstep and RF
observation feeding them is simulated; 💡 real sensors (ADS-B, RF,
camera, ground radar), floor/tag hardware and any real 4 km range are
ideas, not implemented.

## Roadmap to real data: ADS-B ingestion (design only — not implemented)

A future version could feed the existing fusion core with real aircraft
positions from ADS-B. This is a design sketch, **not** existing code and
not a claim that it works today:

1. **Source** — a local ADS-B receiver (e.g. an SDR dongle running a
   decoder such as dump1090/readsb) or a public ADS-B data feed,
   producing timestamped messages with ICAO address, latitude/longitude,
   altitude, ground speed and heading.
2. **Adapter** — a new ingestion module (not present today) that parses
   those messages, converts lat/lon to the local metre grid relative to
   the building, and creates/updates tracks through the same engine API
   the scenarios use, with `source="ADS-B"` (today's labels say
   "ADS-B simulation" precisely because no such feed exists).
3. **Track management** — deduplicate by ICAO address, expire stale
   tracks, smooth jitter (the C++17 Kalman core is the natural place),
   and mark data age so stale positions are never shown as live.
4. **Honest limits** — ADS-B only sees cooperative, transponder-equipped
   aircraft; it would not detect drones, vehicles or people, and range
   would depend on receiver/antenna placement, not on the modeled
   4000 m zone radius. Those target types would each need their own
   real sensor and adapter.

Until that adapter exists and is tested against a real feed, every
aircraft on the canvas remains a scripted simulation track.

## Project layout

```
radar-capture-v3/
├── run_gui.py              # start the interactive GUI
├── run_demo.py             # headless JSON demos
├── config.json             # zones, floor grid, authorized shoe tags
├── preview.png  demo.mp4   # rendered from simulation state
├── radar_capture/
│   ├── engine.py           # fusion/alerting logic (zones, tracks, floor model)
│   ├── models.py           # Track / SensorTile / StepEvent / Alert
│   ├── jamming.py          # receive-only RF jamming detector
│   ├── scenarios.py        # 6 scenarios + SimulationRunner (V3)
│   ├── eventlog.py         # persistent JSONL event log (V3)
│   ├── validation.py       # shared input validation (V3)
│   ├── server.py           # GUI HTTP server + JSON API (V3)
│   ├── render.py           # PIL preview/video renderer (V3)
│   ├── cpp_bridge.py       # bridge to the C++17 core
│   ├── demo.py             # CLI demos
│   └── web/                # local GUI canvas assets (offline)
├── cpp/                    # C++17 Kalman tracker + jamming detector
│   ├── include/radar_capture/  src/  tests/  benchmarks/
├── tests/                  # Python unittest suite
└── docs/                   # STATUS.md, API.md, ARCHITECTURE.md
```

## Configuration

`config.json` sets the zone radii, floor grid (columns/rows/tile size/
origin/pressure threshold) and `authorized_shoe_tags`. Invalid values
are rejected with a clear error at startup instead of crashing later.
Coordinates are local metres relative to the building: +x east, +y
north, bearings are compass degrees (0 = N, 90 = E).

## Stability / error handling

- All public inputs (engine, scenarios, HTTP API) are validated:
  NaN/infinity, strings where numbers belong, booleans, unknown track
  kinds, absurd speeds/positions and malformed JSON all raise/return a
  clear `ValueError` / HTTP 400 — the server and simulation keep running.
- Request bodies are size-capped; unknown routes 404; the simulation
  thread logs and survives unexpected tick errors.
- The event log tolerates corrupt lines and disk errors.
- Deterministic scenarios: same script, same result, every run.

See [`docs/STATUS.md`](docs/STATUS.md) for the detailed honest-status
table, [`docs/API.md`](docs/API.md) for the HTTP API and
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for how the pieces fit.
Version history: [`CHANGELOG.md`](CHANGELOG.md).

## Tests

```bash
python3 -m unittest discover -s tests   # 91 tests
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build && ctest --test-dir cpp/build --output-on-failure
# 2 C++ test suites (tracker + jamming)
```

## Author

**Ahmed Maknoun** — Tunisian student. Web development, databases,
Python and C++, and AI systems.

## License

MIT — see [`LICENSE`](LICENSE).
