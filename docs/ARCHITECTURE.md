# Radar Capture V3 — Architecture

> **Simulation only.** The inputs to every component below are
> scripted/simulated tracks, footsteps and passive RF observations.
> No real ADS-B feed, sensor or hardware is connected; the 4000 m
> radius is a modeled zone, not sensor range; track shapes are display
> icons per known type, not shape recognition. See
> [`STATUS.md`](STATUS.md), including the design-only roadmap for a
> future real ADS-B adapter.

```
                ┌──────────────────────────────────────────────┐
  Browser GUI ──┤ server.py  (stdlib ThreadingHTTPServer)      │
  (web/*.html/  │   SimulationService: play/pause/speed,       │
   js/css)      │   tick thread, validated JSON API            │
                └───────────────┬──────────────────────────────┘
                                │ snapshot() / controls
                ┌───────────────▼──────────────────────────────┐
                │ scenarios.py  SimulationRunner               │
                │   timed scenario scripts (spawns, course     │
                │   changes, floor walks, interference)        │
                └───┬──────────────────┬──────────────────┬────┘
                    │                  │                  │
          ┌─────────▼───────┐ ┌────────▼────────┐ ┌───────▼────────┐
          │ engine.py       │ │ jamming.py      │ │ eventlog.py    │
          │ zones, tracks,  │ │ passive RF      │ │ JSONL persist, │
          │ floor tiles,    │ │ fusion, bearing │ │ filter, export │
          │ friend/unknown  │ │ (receive-only)  │ │                │
          └─────────┬───────┘ └─────────────────┘ └────────────────┘
                    │ models.py + validation.py (shared)
          ┌─────────▼────────────────────────────────────────────┐
          │ cpp/  C++17 core: Kalman tracker + jamming detector  │
          │ (cpp_bridge.py drives radar_core_cli; same zone /    │
          │  classification semantics as the Python engine)     │
          └──────────────────────────────────────────────────────┘
  render.py draws the same snapshot with PIL → preview.png / demo.mp4
```

## Design notes

- **One snapshot contract.** `SimulationRunner.snapshot()` is the only
  thing the GUI, the PIL renderer and API clients consume: tracks (with
  shape/color/zone/trail), tiles, recent steps, jamming assessment,
  recent events, counts. New front-ends need no engine changes.
- **Deterministic simulation.** Scenarios are data (timed spawn /
  manoeuvre / floor-step / interference specs), applied in 0.5 s
  sub-steps so schedules land exactly regardless of GUI speed.
- **Defensive only.** The jamming module analyses passive observations;
  `simulate_jammer()` fabricates observations for testing. Nothing in
  the codebase transmits, and there is no targeting/weapon interface.
- **Validation at the boundary.** `validation.py` funnels every
  untrusted value (config file, API body, direct API call): finite
  numbers only, no booleans-as-numbers, bounded coordinates/speeds,
  known kinds/levels/categories. Failures are `ValueError` / HTTP 400
  with the field name; state is never half-updated.
- **Event log as the audit trail.** Append-only JSONL, sequence
  numbers survive restarts, corrupt lines are skipped + counted,
  rotation at 10 MB, in-memory ring (5 000) for fast UI queries,
  disk errors never take the simulation down.
- **Python ↔ C++ parity.** The C++17 core implements the same zones,
  classification, floor and jamming semantics with a Kalman tracker;
  `run_demo.py --cpp` runs the demo through it via a line protocol.
  The GUI uses the Python runner (scenario scripting lives there).
- **Offline & dependency-light.** GUI = Python stdlib + vanilla
  HTML/CSS/JS (no CDN). Pillow/ffmpeg only for re-rendering media;
  CMake/C++17 only for the native core.

## Coordinates & zones

Local metres, building at (0, 0), +x east, +y north, compass bearings
(0 = N, 90 = E). Zones: ≤ 500 m `critical`, ≤ 2000 m `warning`,
≤ 4000 m `detected` (modeled zone name — nothing is actually sensed),
beyond = not shown. Alerts fire when a simulated track first enters
the outer zone and on inward zone crossings only — staying in a zone
does not spam. Radii are configurable in `config.json`
(`0 < critical < warning < radar` enforced).

## Threading

One simulation thread ticks the runner (0.1 s cadence, speed-scaled,
catch-up capped at 2 s); HTTP handler threads take the same lock for
state reads and controls. The event log has its own lock. A tick
exception is logged as an `error` event instead of killing the thread.
