Honest status: preview is a simulation. MIT 2026.

# Radar Capture

**Radar Capture V3 — full source code, published publicly by Ahmed Maknoun under the MIT License.**

![Radar Capture preview](preview.png)

Radar Capture is a defensive detection system written in Python and C++. It monitors an area divided into detection zones extending up to 4 km, recognises the shapes/signatures of detected objects, and detects jamming/interference affecting the radar signal. It is built for defensive awareness: detecting, classifying, and alerting — not for targeting or offensive use.

## Preview and demo

- **Preview:** [`preview.png`](preview.png)
- **Demo video:** [Watch `demo.mp4`](demo.mp4)

## What is in this repository

- `radar-capture-v3.zip` — the complete Radar Capture V3 source archive (Python and C++ source files). This is the latest full source release.
- `preview.png` — preview image of Radar Capture.
- `demo.mp4` — demo video of Radar Capture in action.
- `radar-capture-v2-private.zip` — the previous Radar Capture v2 source archive.
- `LICENSE` — the MIT License, Copyright (c) 2026 Ahmed Maknoun.
- `README.md` — this explanation.

## Features

- **4 km detection zones** — the monitored area is organised into zones/rings out to a 4 km range, so detections can be located and prioritised by distance and sector.
- **Shape recognition** — detected returns are analysed by shape/signature to help classify what was detected and separate real objects from noise and clutter.
- **Jamming detection** — the system watches for interference/jamming of the radar signal and flags it, so degraded or manipulated readings are recognised instead of being trusted blindly.
- **Defensive by design** — detection, classification, and alerting for situational awareness and protection of people and property.
- **Python + C++** — Python for control logic, processing, and interfacing; C++ for the performance-critical signal/detection work.

## Getting started

1. Download `radar-capture-v3.zip` from this repository (or clone the repository and use the archive inside it).
2. Extract the archive:

   ```bash
   unzip radar-capture-v3.zip
   ```

3. Open the extracted folder and follow the instructions included with the source. In general you will need:
   - Python 3 for the Python components (install any dependencies listed in the archive, e.g. with `pip install -r requirements.txt` if present).
   - A C++ compiler (e.g. g++/clang++ or MSVC) to build the C++ components.
4. Configure your detection zones (range up to 4 km, sectors, and alert thresholds) for your environment, then run the Python entry point included in the archive.

## How it works (overview)

1. **Capture** — radar returns are captured continuously.
2. **Zone mapping** — each return is mapped into the 4 km zone layout by range and sector.
3. **Shape analysis** — the shape/signature of each return is analysed to classify the detection and filter out noise.
4. **Jamming check** — the signal is checked for jamming/interference; affected readings are flagged.
5. **Alert** — classified detections and jamming events are reported so an operator can respond defensively.

## Intended use and responsibility

Radar Capture is published for defensive, educational, and research use. Only operate radar equipment and software where you are legally allowed to do so, and use it responsibly to protect people and property.

## License

MIT License — Copyright (c) 2026 Ahmed Maknoun. See the [`LICENSE`](LICENSE) file in this repository for the full text.

## Author

Ahmed Maknoun — https://github.com/ahmedmaknoun-web
