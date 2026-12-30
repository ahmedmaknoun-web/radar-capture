# Changelog

## Unreleased

- Fixed `RadarEngine.spawn()` failing with a duplicate-id error when a
  manually added track already held the next generated id (e.g.
  `PERSON-001`); it now skips taken ids. Regression test added
  (91 Python tests total).
- C++ build: warning flags are no longer passed to MSVC, and the
  Python bridge's fallback build now compiles `jamming.cpp` too,
  matching the CMake library.
- Added `LICENSE` (MIT) and author/license sections to the README.

## Honest-status documentation

- Added an explicit honest-status table (✅ Implemented / 🎞 Simulation /
  💡 Idea — not implemented) at the top of `README.md` and in detail in
  `docs/STATUS.md`: simulation only, scripted/simulated tracks, icons
  per known type (not shape recognition), 4000 m = modeled zones (not
  sensor range), jamming scoring over passive simulated observations,
  no real ADS-B/hardware yet, plus a design-only "Roadmap to real
  data: ADS-B ingestion" section. Softened wording in README,
  `docs/API.md` and `docs/ARCHITECTURE.md` that could imply real
  detection. No code or behaviour change.

## V3 — 2026-12-16

Built from the V2 prototype (`radar_capture` Python package + `cpp/`
C++17 core, copied without build artifacts).

### Added
- **Interactive GUI** (`run_gui.py`, `radar_capture/web/`): local web
  canvas with radar sweep, labelled 4000/2000/500 m zones, track
  trails, click-a-track details, play/pause/step/reset, speed
  0.25×–8×, scenario picker, manual spawn / floor-step / interference
  controls, smart-floor grid panel, RF jamming panel, track table.
  Shapes: aircraft triangle, drone cube, person circle (blue friend /
  red unknown), vehicle orange circle.
- **Event/alert log system** (`eventlog.py`): persistent JSONL
  (`logs/events.jsonl`), sequence numbers across restarts, rotation,
  corrupt-line tolerance, filter by level/category/track/text in the
  GUI and API, JSON + CSV export.
- **Six simulation scenarios** (`scenarios.py`): Perimeter Watch,
  Drone Swarm, Airport Approach, Night Intrusion, Vehicle Convoy,
  RF Jamming Incident — timed spawns, course changes, floor walks and
  interference on/off, deterministic replay.
- **SimulationRunner** fusing engine + jamming detector + event log
  into one snapshot for GUI/renderer/API.
- **Preview + demo video** (`preview.png`, `demo.mp4`) rendered with
  PIL/ffmpeg from simulation state — simulated tracks, not real
  detections (`radar_capture/render.py`).
- **Docs**: rewritten README with implemented-vs-simulation-vs-idea
  table, `docs/API.md`, `docs/ARCHITECTURE.md`, this changelog.
  (The status table later moved to the top of the README and into
  `docs/STATUS.md` — see Unreleased above.)
- **Tests**: event log, scenarios, validation, HTTP server, renderer
  suites added to the existing engine/jamming/C++-bridge suites.

### Hardened
- Shared input validation (`validation.py`) across engine, models,
  scenarios and HTTP API: NaN/infinity, wrong types, booleans,
  unknown kinds, absurd speeds/positions, malformed/oversized JSON
  bodies and bad config files now fail clearly (ValueError / HTTP 400)
  without crashing or corrupting state.
- Simulation thread and event log survive unexpected errors / disk
  failures; server binds localhost by default.

### Changed
- Track display contract: `shape` field added; colours are now
  plane=cyan, drone=magenta, car=orange, person=blue/red
  (previously everything non-friend was red).
- `demo.py` gained `--scenario`, `--seconds`, `--list-scenarios`.

## V2 (prototype, previous)
Python engine (zones, floor, shoe tags), receive-only RF jamming
detection, C++17 Kalman tracking core + bridge, basic dashboard.
