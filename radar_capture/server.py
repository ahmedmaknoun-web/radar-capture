"""Radar Capture V3 local web GUI server (stdlib only, offline).

Serves the interactive canvas GUI from ``radar_capture/web/`` and a small
JSON API.  Binds to 127.0.0.1 by default.  Every request is validated;
bad input gets a 400 JSON error and never crashes the server or the
simulation thread.  See docs/API.md for the endpoint list.
"""
from __future__ import annotations

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from .eventlog import EventLog
from .scenarios import DEFAULT_SCENARIO, SimulationRunner, list_scenarios
from .validation import finite_float

ROOT = Path(__file__).resolve().parents[1]
WEB = Path(__file__).resolve().parent / "web"
MAX_BODY_BYTES = 64 * 1024
SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0)
STATIC = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}


class SimulationService:
    """Thread-safe wrapper: runner + play/pause/speed + tick thread."""

    def __init__(self, config: dict | None = None,
                 event_log: EventLog | None = None,
                 scenario_name: str = DEFAULT_SCENARIO) -> None:
        self.runner = SimulationRunner(config, event_log, scenario_name)
        self.playing = True
        self.speed = 1.0
        self.lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.runner.event_log.record(
            "info", "system", "Radar Capture V3 simulation started",
            sim_time_s=0.0)

    def start(self) -> None:
        self._thread = threading.Thread(target=self._loop, daemon=True,
                                        name="radar-sim")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _loop(self) -> None:
        last = time.monotonic()
        while not self._stop.wait(0.1):
            now = time.monotonic()
            elapsed, last = now - last, now
            if not self.playing:
                continue
            try:
                with self.lock:
                    # Cap catch-up so a stalled process cannot jump far.
                    self.runner.tick(min(elapsed * self.speed, 2.0))
            except Exception as exc:  # simulation must never die silently
                self.runner.event_log.record(
                    "error", "system", f"simulation tick error: {exc}",
                    sim_time_s=self.runner.sim_time_s)

    def state(self) -> dict:
        with self.lock:
            snap = self.runner.snapshot()
        snap["playing"] = self.playing
        snap["speed"] = self.speed
        return snap

    def control(self, payload: dict) -> dict:
        action = payload.get("action")
        with self.lock:
            if action == "play":
                self.playing = True
            elif action == "pause":
                self.playing = False
            elif action == "speed":
                speed = finite_float("speed", payload.get("speed"), 0.05, 16.0)
                if speed not in SPEEDS:
                    raise ValueError(
                        f"speed must be one of {', '.join(map(str, SPEEDS))}")
                self.speed = speed
            elif action == "step":
                seconds = finite_float("seconds", payload.get("seconds", 1.0),
                                       0.05, 60.0)
                self.runner.tick(seconds)
            elif action == "reset":
                self.runner.reset()
            else:
                raise ValueError(
                    "action must be play, pause, speed, step or reset")
            self.runner.event_log.record(
                "info", "control", f"Control: {action}",
                sim_time_s=self.runner.sim_time_s)
        return {"playing": self.playing, "speed": self.speed,
                "sim_time_s": self.runner.sim_time_s}


def make_handler(service: SimulationService):
    class Handler(BaseHTTPRequestHandler):
        server_version = "RadarCaptureV3/3.0"

        def _send(self, body: bytes, content_type: str, status: int = 200,
                  extra_headers: dict | None = None) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for key, value in (extra_headers or {}).items():
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, data, status: int = 200) -> None:
            self._send(json.dumps(data, ensure_ascii=False).encode(),
                       "application/json; charset=utf-8", status)

        def _error(self, message: str, status: int = 400) -> None:
            self._json({"error": message}, status)

        def _read_json_body(self) -> dict:
            length = self.headers.get("Content-Length")
            if length is None:
                return {}
            try:
                size = int(length)
            except ValueError:
                raise ValueError("invalid Content-Length")
            if size < 0 or size > MAX_BODY_BYTES:
                raise ValueError(f"body must be at most {MAX_BODY_BYTES} bytes")
            raw = self.rfile.read(size) if size else b"{}"
            try:
                data = json.loads(raw or b"{}")
            except (json.JSONDecodeError, UnicodeDecodeError) as exc:
                raise ValueError(f"body is not valid JSON: {exc}")
            if not isinstance(data, dict):
                raise ValueError("body must be a JSON object")
            return data

        @staticmethod
        def _event_filters(query: dict) -> dict:
            def one(name):
                values = query.get(name)
                return values[0] if values else None
            limit_raw = one("limit") or "200"
            try:
                limit = int(limit_raw)
            except ValueError:
                raise ValueError("limit must be an integer")
            return {"level": one("level"), "category": one("category"),
                    "track_id": one("track_id"), "text": one("q"),
                    "limit": max(1, min(limit, 5000))}

        def do_GET(self) -> None:  # noqa: N802 - stdlib API
            try:
                parsed = urlparse(self.path)
                path, query = parsed.path, parse_qs(parsed.query)
                if path in STATIC:
                    filename, content_type = STATIC[path]
                    self._send((WEB / filename).read_bytes(), content_type)
                elif path == "/api/state":
                    self._json(service.state())
                elif path == "/api/scenarios":
                    self._json({"scenarios": list_scenarios()})
                elif path == "/api/events":
                    filters = self._event_filters(query)
                    events = service.runner.event_log.query(**filters)
                    self._json({"events": events, "count": len(events),
                                "stats": service.runner.event_log.stats()})
                elif path == "/api/events/export":
                    filters = self._event_filters(query)
                    fmt = (query.get("format") or ["json"])[0]
                    events = service.runner.event_log.query(**filters)
                    log = service.runner.event_log
                    if fmt == "json":
                        body, ctype, name = (log.export_json(events),
                                             "application/json",
                                             "radar-events.json")
                    elif fmt == "csv":
                        body, ctype, name = (log.export_csv(events),
                                             "text/csv; charset=utf-8",
                                             "radar-events.csv")
                    else:
                        raise ValueError("format must be json or csv")
                    self._send(body.encode(), ctype, extra_headers={
                        "Content-Disposition":
                            f'attachment; filename="{name}"'})
                elif path == "/api/health":
                    self._json({"status": "ok", "version": "3.0",
                                "sim_time_s": service.runner.sim_time_s})
                else:
                    self._error("not found", 404)
            except ValueError as exc:
                self._error(str(exc), 400)
            except BrokenPipeError:
                pass
            except Exception as exc:  # never crash on a request
                self._error(f"internal error: {exc}", 500)

        def do_POST(self) -> None:  # noqa: N802 - stdlib API
            try:
                path = urlparse(self.path).path
                payload = self._read_json_body()
                runner = service.runner
                if path == "/api/control":
                    self._json(service.control(payload))
                elif path == "/api/scenario":
                    name = payload.get("name")
                    if not isinstance(name, str):
                        raise ValueError("name must be a scenario name string")
                    with service.lock:
                        info = runner.load_scenario(name)
                    self._json({"scenario": info})
                elif path == "/api/spawn":
                    kind = payload.get("kind")
                    with service.lock:
                        if kind == "friend":
                            track = runner.manual_friend()
                        else:
                            track = runner.manual_spawn(kind)
                    self._json({"track": track}, 201)
                elif path == "/api/step":
                    with service.lock:
                        step = runner.manual_step(
                            payload.get("x_m"), payload.get("y_m"),
                            payload.get("pressure", 0.9),
                            payload.get("shoe_tag_id"))
                    self._json({"step": step})
                elif path == "/api/jamming":
                    enabled = payload.get("enabled")
                    if not isinstance(enabled, bool):
                        raise ValueError("enabled must be true or false")
                    with service.lock:
                        state = runner.manual_jammer(
                            enabled,
                            payload.get("x_m", 850.0),
                            payload.get("y_m", 150.0),
                            payload.get("power_dbm", -30.0))
                    self._json({"jamming": state})
                elif path == "/api/tick":
                    seconds = finite_float("seconds",
                                           payload.get("seconds", 1.0),
                                           0.0, 600.0)
                    with service.lock:
                        runner.tick(seconds)
                    self._json({"sim_time_s": runner.sim_time_s})
                else:
                    self._error("not found", 404)
            except ValueError as exc:
                self._error(str(exc), 400)
            except BrokenPipeError:
                pass
            except Exception as exc:
                self._error(f"internal error: {exc}", 500)

        def log_message(self, format, *args) -> None:  # quiet
            return

    return Handler


def create_server(host: str = "127.0.0.1", port: int = 8765,
                  config: dict | None = None,
                  event_log: EventLog | None = None,
                  scenario_name: str = DEFAULT_SCENARIO
                  ) -> tuple[ThreadingHTTPServer, SimulationService]:
    service = SimulationService(config, event_log, scenario_name)
    server = ThreadingHTTPServer((host, port), make_handler(service))
    server.daemon_threads = True
    return server, service


def load_config(path: Path) -> dict | None:
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise SystemExit(f"Invalid config {path}: {exc}")
    if not isinstance(data, dict):
        raise SystemExit(f"Invalid config {path}: top level must be an object")
    return data


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description="Radar Capture V3 interactive GUI (local web canvas)")
    parser.add_argument("--host", default="127.0.0.1",
                        help="bind address (default localhost only)")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--scenario", default=DEFAULT_SCENARIO,
                        help="starting scenario name (see /api/scenarios)")
    parser.add_argument("--config", default=str(ROOT / "config.json"))
    parser.add_argument("--event-log",
                        default=str(ROOT / "logs" / "events.jsonl"),
                        help="persistent JSONL event log path")
    parser.add_argument("--no-event-log", action="store_true",
                        help="keep events in memory only")
    args = parser.parse_args(argv)
    if not 0 <= args.port <= 65535:
        parser.error("--port must be within 0..65535")

    config = load_config(Path(args.config))
    event_log = EventLog(None if args.no_event_log else args.event_log)
    try:
        server, service = create_server(args.host, args.port, config,
                                        event_log, args.scenario)
    except ValueError as exc:
        raise SystemExit(f"Cannot start: {exc}")
    service.start()
    host, port = server.server_address[:2]
    print(f"Radar Capture V3 GUI: http://{host}:{port}")
    print(f"Scenario: {args.scenario} · event log: "
          f"{'in-memory' if args.no_event_log else args.event_log}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping…")
    finally:
        service.stop()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
