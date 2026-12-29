# Radar Capture V3 — Honest status

**This project is a simulation only.** It does not detect real aircraft,
drones, vehicles or people, and it is not a working 4 km detection
system. There is **no real ADS-B feed and no sensor hardware** connected
or implemented yet. Every track, footstep and RF observation shown by
the GUI, the API, the preview image and the demo video is scripted /
simulated. This page is the detailed version of the status table at the
top of [`../README.md`](../README.md); if any other document seems to
claim more than this page, this page wins.

## Status table

| Status | Capability | Detail |
|---|---|---|
| ✅ Implemented | Zone / alert logic | 4000 / 2000 / 500 m are **modeled radii**; alerts fire when a (simulated) track enters the outer zone or crosses inward, without repeat spam. Python + C++17. |
| ✅ Implemented | Track model | Position, velocity, altitude, heading/bearing, trails, zone assignment, in local metres relative to the building. |
| ✅ Implemented | Friend / unknown classification | A person track whose shoe-tag ID is in the configured `authorized_shoe_tags` list is "friend" (blue); everyone else is "unknown" (red). The tag is just an ID string in the simulation — no tag hardware is read. |
| ✅ Implemented | Smart-floor software model | 12×8 tile grid, pressure threshold, step coordinates and friend/unknown colouring. It models tiles; no physical tile exists. |
| ✅ Implemented | Jamming-scoring logic | Fuses noise-floor rise + GPS-quality + link-loss evidence with debounce/hysteresis and estimates an interference bearing. Receive-only by design: nothing is transmitted, jammed or targeted. Its *inputs* are simulated (see below). |
| ✅ Implemented | C++17 tracking core | Kalman tracker + jamming detector under `cpp/`, driven from Python via `cpp_bridge.py`, with its own tests/benchmark. It tracks simulated inputs; it is not connected to any sensor. |
| ✅ Implemented | Interactive GUI | Local web canvas (stdlib server, vanilla JS, offline): play/pause/step/speed, scenario picker, manual spawns, click-a-track details, floor and jamming panels. |
| ✅ Implemented | Event / alert log | Persistent JSONL with sequence numbers, rotation, corrupt-line tolerance, filtering and JSON/CSV export. It logs simulation events. |
| ✅ Implemented | Six scenarios | Deterministic timed scripts (spawns, course changes, floor walks, simulated interference on/off). |
| ✅ Implemented | Input validation | NaN/infinity, wrong types, absurd values and malformed JSON are rejected clearly (ValueError / HTTP 400) without crashing the simulation. |
| ✅ Implemented | Preview + demo video | `preview.png` / `demo.mp4` rendered from simulation state. They show simulated tracks, not real detections. |
| 🎞 Simulation | All tracks | Aircraft, drone, vehicle and person movement is scripted: fixed velocities, timed spawns and course changes from `scenarios.py`, or manual GUI spawns. No track comes from a sensor. |
| 🎞 Simulation | Track `source` labels | Labels such as "ADS-B simulation", "RF/camera simulation" and "ground sensor simulation" name the sensor that *would* provide such a track in a real system. The word "simulation" is literal. |
| 🎞 Simulation | Icons, not shape recognition | Each track is drawn with a fixed icon for its already-known type: plane = cyan triangle, drone = magenta cube, person = circle (blue friend / red unknown), vehicle = orange circle. The type is known because the scenario created the track. There is no camera, image processing or classifier recognizing shapes. |
| 🎞 Simulation | "4 km" | 4000 m is the radius of the outermost **modeled zone** drawn on the canvas — not a measured or claimed sensor range. Nothing senses anything at 4 km, or at any distance. |
| 🎞 Simulation | RF interference + node observations | The scenario "jammer" fabricates the passive observations (noise rise, GPS/link degradation at 8 modeled RF nodes, via a path-loss model) that real receivers *would* report. No receiver is read; nothing is transmitted. |
| 🎞 Simulation | Footsteps | Steps are fed to the floor model by scenario scripts or the GUI/API. No pressure sensor is read. |
| 💡 Idea — not implemented | Real ADS-B ingestion | Design only; see roadmap below. No decoder, feed client or adapter code exists. |
| 💡 Idea — not implemented | Other real sensor feeds | RF drone detection, cameras, ground radar: no adapters, no hardware, no code. |
| 💡 Idea — not implemented | Physical floor tiles + shoe tags | Tile/tag IDs and coordinates are modeled in software; the BLE tag and pressure-tile hardware do not exist in this project. |
| 💡 Idea — not implemented | Real 4 km detection range | Would need layered real sensors with their own ranges and blind spots; the software zones being exact does not make sensing real. |
| 💡 Idea — not implemented | Maps / GPS, multi-site, accounts | Local metre grid only; no map tiles, no GPS coordinates, no multi-site fusion, no user accounts. |

## Roadmap to real data: ADS-B ingestion (design only — not implemented)

The fusion/alerting core consumes track-shaped inputs (position,
velocity, altitude, type, source), so it *could* accept a real ADS-B
feed in the future. The following is a design sketch for that work. It
is **not implemented**, has not been tested against any real feed, and
must not be described as an existing capability:

1. **Source** — a local ADS-B receiver (SDR dongle + a decoder such as
   dump1090/readsb) or a public ADS-B data feed, emitting timestamped
   messages: ICAO address, latitude/longitude, altitude, ground speed,
   heading, vertical rate.
2. **Adapter module (to be written)** — parse decoder output (e.g.
   SBS/Beast/JSON), convert lat/lon to the local metre grid relative to
   the building's configured position, and create/update engine tracks
   through the same API the scenarios use, with `source="ADS-B"`.
   Today's "ADS-B simulation" label exists precisely because this
   adapter does not.
3. **Track management** — key tracks by ICAO address, expire them after
   a staleness timeout, smooth position jitter (the C++17 Kalman core
   is the natural place), handle duplicate/out-of-order messages, and
   expose data age in the snapshot so stale positions are never
   presented as live.
4. **Validation before any claim** — replay recorded real ADS-B traffic
   through the adapter in tests, then run it against a live receiver
   and compare displayed tracks with a known reference before calling
   any of it "detection".
5. **Honest limits** — ADS-B only covers cooperative,
   transponder-equipped aircraft. It cannot see drones, vehicles or
   people, and real range depends on antenna placement and line of
   sight — it would not be "4 km" just because the outer modeled zone
   is 4000 m. Each other target type would need its own real sensor,
   adapter and validation.

Until steps 1–4 exist, every aircraft on the canvas is a scripted
simulation track, and the correct description of this project remains:
**a defensive-perimeter alerting simulation with real software logic
and simulated inputs.**
