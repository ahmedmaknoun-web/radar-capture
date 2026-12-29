"""Offline frame renderer (PIL) for preview image + demo video.

Draws the same picture as the web GUI -- zones, track shapes, smart
floor, jamming panel, event log -- from a runner snapshot, so the
preview/video are honest renders of the real simulation state, not
mock-ups.  ``python -m radar_capture.render`` regenerates
``preview.png`` and ``demo.mp4`` (video needs ffmpeg on PATH).
"""
from __future__ import annotations

import argparse
import math
import shutil
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from .eventlog import EventLog
from .scenarios import SimulationRunner

ROOT = Path(__file__).resolve().parents[1]
COLORS = {
    "blue": (77, 163, 255), "red": (255, 91, 91), "orange": (255, 160, 46),
    "cyan": (57, 213, 232), "magenta": (232, 110, 232),
}
BG = (5, 13, 24)
CARD = (11, 26, 46)
LINE = (30, 64, 102)
TEXT = (232, 242, 255)
MUTED = (157, 184, 212)
GREEN = (61, 220, 132)
AMBER = (255, 184, 77)
RED = (255, 91, 91)

_FONT_DIR = Path("/usr/share/fonts/truetype/dejavu")


def _font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    try:
        return ImageFont.truetype(str(_FONT_DIR / name), size)
    except OSError:
        return ImageFont.load_default(size=size)


def _panel(draw, box, title, scale):
    draw.rounded_rectangle(box, radius=int(14 * scale), fill=CARD,
                           outline=LINE, width=max(1, int(2 * scale)))
    draw.text((box[0] + 16 * scale, box[1] + 10 * scale), title,
              font=_font(int(19 * scale), bold=True), fill=TEXT)
    return box[1] + 44 * scale


def _draw_track(draw, track, cx, cy, scale_px, s):
    x = cx + track["x_m"] * scale_px
    y = cy - track["y_m"] * scale_px
    color = COLORS.get(track["color"], TEXT)
    trail = track.get("trail") or []
    if len(trail) > 1:
        pts = [(cx + tx * scale_px, cy - ty * scale_px) for tx, ty in trail]
        draw.line(pts, fill=tuple(c // 2 for c in color), width=max(1, int(2 * s)))
    r = 11 * s
    if track["kind"] == "plane":                      # triangle
        a = math.radians(track["heading_deg"] - 90)
        pts = []
        for i in range(3):
            ang = a + i * 2 * math.pi / 3
            rr = r * 1.25 if i == 0 else r * 0.9
            pts.append((x + rr * math.cos(ang), y + rr * math.sin(ang)))
        draw.polygon(pts, fill=color, outline=BG)
    elif track["kind"] == "drone":                    # cube
        d = 6 * s
        draw.rectangle([x - r, y - r + d, x + r, y + r + d],
                       fill=color, outline=BG)
        draw.polygon([(x - r, y - r + d), (x - r + d, y - r),
                      (x + r + d, y - r), (x + r, y - r + d)],
                     fill=tuple(min(255, c + 40) for c in color), outline=BG)
        draw.polygon([(x + r, y - r + d), (x + r + d, y - r),
                      (x + r + d, y + r), (x + r, y + r + d)],
                     fill=tuple(c * 2 // 3 for c in color), outline=BG)
    else:                                             # person / car circle
        rr = r if track["kind"] == "car" else r * 0.9
        draw.ellipse([x - rr, y - rr, x + rr, y + rr], fill=color, outline=BG)
        if track["kind"] == "car":
            draw.ellipse([x - rr - 5 * s, y - rr - 5 * s,
                          x + rr + 5 * s, y + rr + 5 * s],
                         outline=COLORS["orange"], width=max(2, int(3 * s)))
    draw.text((x + 16 * s, y - 9 * s),
              f"{track['track_id']} · {track['distance_m']:.0f} m",
              font=_font(int(15 * s), bold=True), fill=TEXT)


def render_frame(snap: dict, width: int = 1600, height: int = 1000,
                 sweep_deg: float = 40.0) -> Image.Image:
    s = width / 1600.0
    img = Image.new("RGB", (width, height), BG)
    draw = ImageDraw.Draw(img, "RGBA")
    # header
    draw.text((28 * s, 18 * s), "Radar Capture V3", font=_font(int(34 * s), True),
              fill=TEXT)
    draw.text((28 * s, 62 * s),
              "Defensive perimeter simulation · blue = friend (shoe tag) · "
              "red = unknown · orange = vehicle",
              font=_font(int(17 * s)), fill=MUTED)
    jam = (snap.get("jamming") or {}).get("assessment") or {}
    badge = {"none": ("RF CLEAR", GREEN), "suspected": ("RF SUSPECTED", AMBER),
             "confirmed": ("RF JAMMING CONFIRMED", RED)}.get(
                 jam.get("level", "none"), ("RF CLEAR", GREEN))
    header_right = (f"T+{snap['sim_time_s']:.0f}s · "
                    f"{snap['counts']['detected']} detected · {badge[0]}")
    tw = draw.textlength(header_right, font=_font(int(20 * s), True))
    draw.text((width - tw - 28 * s, 30 * s), header_right,
              font=_font(int(20 * s), True), fill=badge[1])

    # radar panel (square, left)
    top = 104 * s
    radar_size = height - top - 24 * s
    box = [24 * s, top, 24 * s + radar_size, top + radar_size]
    draw.rounded_rectangle(box, radius=int(16 * s), fill=(6, 21, 37),
                           outline=LINE, width=max(1, int(2 * s)))
    cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    scale_px = (radar_size / 2 - 26 * s) / 4000.0
    # sweep wedge
    draw.pieslice([cx - 4000 * scale_px, cy - 4000 * scale_px,
                   cx + 4000 * scale_px, cy + 4000 * scale_px],
                  start=sweep_deg - 28, end=sweep_deg,
                  fill=(57, 213, 232, 26))
    for radius, color, label in (
            (4000, (43, 108, 176), "4000 m — detected"),
            (3000, (27, 64, 102), "3000 m"),
            (2000, AMBER, "2000 m — warning"),
            (1000, (27, 64, 102), "1000 m"),
            (500, RED, "500 m — critical")):
        r = radius * scale_px
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], outline=color,
                     width=max(1, int((3 if radius in (500, 2000) else 1.5) * s)))
        label_font = _font(int(15 * s), True)
        label_x = (cx - draw.textlength(label, font=label_font) - 8 * s
                   if radius == 500 else cx + 8 * s)
        draw.text((label_x, cy - r + 4 * s), label,
                  font=label_font, fill=color)
    for deg in range(0, 360, 30):
        a = math.radians(deg)
        draw.line([cx, cy, cx + 4000 * scale_px * math.sin(a),
                   cy - 4000 * scale_px * math.cos(a)],
                  fill=(20, 48, 79), width=1)
    # jamming bearing wedge
    if jam.get("level") not in (None, "none") and jam.get("bearing_deg") is not None:
        centre = jam["bearing_deg"] - 90
        draw.pieslice([cx - 4000 * scale_px, cy - 4000 * scale_px,
                       cx + 4000 * scale_px, cy + 4000 * scale_px],
                      start=centre - 18, end=centre + 18,
                      fill=(255, 60, 60, 34) if jam["level"] == "confirmed"
                      else (255, 184, 77, 30))
    for node in (snap.get("jamming") or {}).get("rf_nodes", []):
        nx, ny = cx + node["x_m"] * scale_px, cy - node["y_m"] * scale_px
        draw.rectangle([nx - 3 * s, ny - 3 * s, nx + 3 * s, ny + 3 * s],
                       fill=GREEN)
    draw.rectangle([cx - 9 * s, cy - 9 * s, cx + 9 * s, cy + 9 * s],
                   fill=(255, 255, 255), outline=BG)
    draw.text((cx - 38 * s, cy + 14 * s), "BUILDING",
              font=_font(int(15 * s), True), fill=TEXT)
    draw.text((cx - 6 * s, box[1] + 8 * s), "N", font=_font(int(17 * s), True),
              fill=MUTED)
    for track in snap["tracks"]:
        _draw_track(draw, track, cx, cy, scale_px, s)

    # right column
    rx0 = box[2] + 18 * s
    rx1 = width - 24 * s
    # jamming panel
    y = _panel(draw, [rx0, top, rx1, top + 252 * s],
               "RF jamming detection (receive-only)", s)
    score = jam.get("score", 0.0)
    draw.rounded_rectangle([rx0 + 16 * s, y, rx1 - 16 * s, y + 16 * s],
                           radius=int(8 * s), fill=(8, 22, 39), outline=LINE)
    if score > 0:
        draw.rounded_rectangle(
            [rx0 + 16 * s, y, rx0 + 16 * s + (rx1 - rx0 - 32 * s) * score,
             y + 16 * s], radius=int(8 * s),
            fill=RED if jam.get("level") == "confirmed" else AMBER)
    y += 30 * s
    bearing = ("—" if jam.get("bearing_deg") is None
               else f"{jam['bearing_deg']:.0f}° (conf {jam['bearing_confidence']:.2f})")
    rows = [
        ("Level", str(jam.get("level", "none")).upper()),
        ("Score", f"{score:.2f}"),
        ("Spectrum / GPS / link",
         f"{jam.get('spectrum_score', 0):.0%} / "
         f"{(jam.get('gps_score') or 0):.0%} / {jam.get('link_score', 0):.0%}"),
        ("Noise rise max / mean",
         f"{jam.get('max_noise_rise_db', 0)} dB / {jam.get('mean_noise_rise_db', 0)} dB"),
        ("Interference bearing", bearing),
        ("Passive RF nodes", str(jam.get("node_count", 0))),
    ]
    for label, value in rows:
        draw.text((rx0 + 16 * s, y), label, font=_font(int(16 * s)), fill=MUTED)
        vw = draw.textlength(value, font=_font(int(16 * s), True))
        draw.text((rx1 - 16 * s - vw, y), value,
                  font=_font(int(16 * s), True), fill=TEXT)
        y += 27 * s
    # smart floor panel
    floor_top = top + 268 * s
    y = _panel(draw, [rx0, floor_top, rx1, floor_top + 300 * s],
               "Smart floor — sensor tiles", s)
    tiles = snap.get("tiles", [])
    if tiles:
        min_x = min(t["center_x_m"] - t["size_m"] / 2 for t in tiles)
        max_x = max(t["center_x_m"] + t["size_m"] / 2 for t in tiles)
        min_y = min(t["center_y_m"] - t["size_m"] / 2 for t in tiles)
        max_y = max(t["center_y_m"] + t["size_m"] / 2 for t in tiles)
        gx0, gy0, gx1, gy1 = rx0 + 16 * s, y, rx1 - 16 * s, floor_top + 284 * s
        recent = {st["tile_id"]: st for st in snap.get("recent_steps", [])}
        for tile in tiles:
            step = recent.get(tile["tile_id"])
            if step:
                age = snap["sim_time_s"] - (step.get("sim_time_s") or 0)
                alpha = max(0.3, 1 - age / 25)
                base = COLORS["blue"] if step["color"] == "blue" else COLORS["red"]
                fill = tuple(int(c * alpha + 13 * (1 - alpha)) for c in base)
            else:
                fill = (13, 33, 56)
            x0 = gx0 + (tile["center_x_m"] - tile["size_m"] / 2 - min_x) / (max_x - min_x) * (gx1 - gx0)
            x1 = gx0 + (tile["center_x_m"] + tile["size_m"] / 2 - min_x) / (max_x - min_x) * (gx1 - gx0)
            y1 = gy0 + (max_y - (tile["center_y_m"] - tile["size_m"] / 2)) / (max_y - min_y) * (gy1 - gy0)
            y0 = gy0 + (max_y - (tile["center_y_m"] + tile["size_m"] / 2)) / (max_y - min_y) * (gy1 - gy0)
            draw.rectangle([x0 + 1, y0 + 1, x1 - 1, y1 - 1], fill=fill)
    # event log panel
    ev_top = floor_top + 316 * s
    ev_bottom = height - 24 * s
    y = _panel(draw, [rx0, ev_top, rx1, ev_bottom], "Event / alert log", s)
    level_color = {"critical": RED, "warning": AMBER, "floor_step": GREEN,
                   "detected": COLORS["cyan"], "info": MUTED, "error": RED}
    for event in reversed(snap.get("events", [])[-9:]):
        if y > ev_bottom - 30 * s:
            break
        draw.text((rx0 + 16 * s, y),
                  f"T+{(event.get('sim_time_s') or 0):.0f}s",
                  font=_font(int(14 * s)), fill=MUTED)
        draw.text((rx0 + 78 * s, y), str(event.get("level", "")).upper(),
                  font=_font(int(13 * s), True),
                  fill=level_color.get(event.get("level"), MUTED))
        msg = str(event.get("message", ""))
        while msg and draw.textlength(msg, font=_font(int(14 * s))) > rx1 - rx0 - 210 * s:
            msg = msg[:-2]
        draw.text((rx0 + 196 * s, y), msg, font=_font(int(14 * s)), fill=TEXT)
        y += 26 * s
    return img


def make_preview(path: Path, scenario: str = "perimeter_watch",
                 at_s: float = 34.0) -> Path:
    runner = SimulationRunner(event_log=EventLog(), scenario_name=scenario)
    snap = runner.snapshot()
    t = 0.0
    while t < at_s:
        snap = runner.tick(min(1.0, at_s - t))
        t += 1.0
    img = render_frame(snap, 1600, 1000, sweep_deg=55)
    path.parent.mkdir(parents=True, exist_ok=True)
    img.save(path)
    return path


def make_video(path: Path, scenario: str = "perimeter_watch",
               seconds: float = 12.0, fps: int = 12,
               sim_speed: float = 3.0, width: int = 1280,
               height: int = 800) -> Path:
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        raise RuntimeError("ffmpeg not found on PATH; cannot render demo.mp4")
    runner = SimulationRunner(event_log=EventLog(), scenario_name=scenario)
    frames = int(seconds * fps)
    proc = subprocess.Popen(
        [ffmpeg, "-y", "-f", "image2pipe", "-framerate", str(fps),
         "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p",
         "-crf", "20", "-movflags", "+faststart", str(path)],
        stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE)
    try:
        for frame in range(frames):
            snap = runner.tick(sim_speed / fps)
            img = render_frame(snap, width, height,
                               sweep_deg=(frame * 360 / (fps * 2.4)) % 360)
            img.save(proc.stdin, format="PNG")
    finally:
        if proc.stdin:
            proc.stdin.close()
    stderr = proc.stderr.read().decode(errors="replace") if proc.stderr else ""
    if proc.wait() != 0:
        raise RuntimeError(f"ffmpeg failed:\n{stderr[-2000:]}")
    return path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Render Radar Capture V3 media")
    parser.add_argument("--preview", default=str(ROOT / "preview.png"))
    parser.add_argument("--video", default=str(ROOT / "demo.mp4"))
    parser.add_argument("--scenario", default="perimeter_watch")
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args(argv)
    print("preview:", make_preview(Path(args.preview), args.scenario))
    if not args.no_video:
        print("video:", make_video(Path(args.video), args.scenario))
    return 0


if __name__ == "__main__":
    sys.exit(main())
