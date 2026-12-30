"""Python bridge to the C++17 Radar Capture tracking core.

The bridge drives ``radar_core_cli`` over a small line protocol and parses
one JSON object per command. Defensive detection/alerting only.

Build the core first::

    cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
    cmake --build cpp/build

or let :func:`ensure_built` compile it with a system C++17 compiler.
Set ``RADAR_CORE_BIN`` to override the binary location.
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
from pathlib import Path
from typing import Iterable, Mapping, Optional

PROTOTYPE_DIR = Path(__file__).resolve().parents[1]
DEFAULT_BINARY = PROTOTYPE_DIR / "cpp" / "build" / "radar_core_cli"


class CppCoreUnavailable(RuntimeError):
    """Raised when the C++ core binary cannot be found or built."""


def find_binary() -> Optional[Path]:
    env = os.environ.get("RADAR_CORE_BIN")
    if env and Path(env).is_file():
        return Path(env)
    if DEFAULT_BINARY.is_file():
        return DEFAULT_BINARY
    return None


def ensure_built() -> Path:
    """Return the core binary, building it with g++/clang++ if needed."""
    found = find_binary()
    if found:
        return found
    compiler = shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        raise CppCoreUnavailable(
            "radar_core_cli not built and no C++ compiler found; "
            "build cpp/ with CMake or set RADAR_CORE_BIN"
        )
    DEFAULT_BINARY.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            compiler, "-std=c++17", "-O2", "-Wall", "-Wextra",
            f"-I{PROTOTYPE_DIR / 'cpp' / 'include'}",
            str(PROTOTYPE_DIR / "cpp" / "src" / "tracker.cpp"),
            str(PROTOTYPE_DIR / "cpp" / "src" / "jamming.cpp"),
            str(PROTOTYPE_DIR / "cpp" / "src" / "main.cpp"),
            "-o", str(DEFAULT_BINARY),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    return DEFAULT_BINARY


_TOKEN = re.compile(r"^[A-Za-z0-9_.\-]+$")
_KINDS = {"plane", "drone", "car", "person"}


def _check_token(value: str, what: str) -> str:
    if not _TOKEN.match(value or ""):
        raise ValueError(f"{what} must be a single token [A-Za-z0-9_.-]: {value!r}")
    return value


def _check_number(value, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not math.isfinite(value):
        raise ValueError(f"{what} must be a finite number: {value!r}")
    return float(value)


class CppTracker:
    """Stateful session with the C++ tracking core.

    ``authorized_shoe_tags`` are sent before the first frame/step, matching
    ``config.json`` so blue/red classification stays consistent with the
    Python engine.
    """

    def __init__(
        self,
        authorized_shoe_tags: Iterable[str] = (),
        binary: Optional[Path] = None,
        config: Optional[Mapping] = None,
    ) -> None:
        self.binary = binary or ensure_built()
        self._proc = subprocess.Popen(
            [str(self.binary)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        if config:
            floor = config.get("floor", {})
            reply = self._command(
                "CONFIG {radar} {warning} {critical} {cols} {rows} {tile} "
                "{ox} {oy} {pressure}".format(
                    radar=_check_number(config.get("radar_radius_m", 4000), "radar_radius_m"),
                    warning=_check_number(config.get("warning_radius_m", 2000), "warning_radius_m"),
                    critical=_check_number(config.get("critical_radius_m", 500), "critical_radius_m"),
                    cols=int(floor.get("columns", 12)),
                    rows=int(floor.get("rows", 8)),
                    tile=_check_number(floor.get("tile_size_m", 0.5), "tile_size_m"),
                    ox=_check_number(floor.get("origin_x_m", -3.0), "origin_x_m"),
                    oy=_check_number(floor.get("origin_y_m", -2.0), "origin_y_m"),
                    pressure=_check_number(floor.get("pressure_threshold", 0.35), "pressure_threshold"),
                )
            )
            if "error" in reply:
                raise CppCoreUnavailable(f"core rejected config: {reply['error']}")
        for tag in authorized_shoe_tags:
            self._command(f"TAG {_check_token(tag, 'shoe_tag_id')}")

    def _command(self, line: str) -> dict:
        if self._proc.poll() is not None:
            raise CppCoreUnavailable("radar_core_cli exited unexpectedly")
        assert self._proc.stdin and self._proc.stdout
        self._proc.stdin.write(line + "\n")
        self._proc.stdin.flush()
        reply = self._proc.stdout.readline()
        if not reply:
            raise CppCoreUnavailable("radar_core_cli closed its output")
        return json.loads(reply)

    def detect_step(
        self,
        x_m: float,
        y_m: float,
        pressure: float = 1.0,
        shoe_tag_id: Optional[str] = None,
    ) -> Optional[dict]:
        reply = self._command(
            "STEP {} {} {} {}".format(
                _check_number(x_m, "x_m"),
                _check_number(y_m, "y_m"),
                _check_number(pressure, "pressure"),
                _check_token(shoe_tag_id, "shoe_tag_id") if shoe_tag_id else "-",
            )
        )
        if "error" in reply:
            raise CppCoreUnavailable(f"core rejected STEP: {reply['error']}")
        return reply.get("step")

    def update(self, dt_seconds: float, measurements: Iterable[Mapping]) -> dict:
        """Send one frame of measurements; returns tracks + alerts as dicts.

        Each measurement mapping needs ``kind``, ``x_m``, ``y_m`` and may
        carry ``altitude_m``, ``shoe_tag_id`` and ``source``.
        """
        rows = list(measurements)
        dt_seconds = _check_number(dt_seconds, "dt_seconds")
        if dt_seconds < 0:
            raise ValueError("dt_seconds cannot be negative")
        lines = []
        for m in rows:
            kind = m.get("kind")
            if kind not in _KINDS:
                raise ValueError(f"unknown kind: {kind!r}")
            tag = m.get("shoe_tag_id")
            source = " ".join(str(m.get("source", "simulation")).split())
            lines.append(
                "M {kind} {x} {y} {alt} {tag} {source}".format(
                    kind=kind,
                    x=_check_number(m.get("x_m"), "x_m"),
                    y=_check_number(m.get("y_m"), "y_m"),
                    alt=_check_number(m.get("altitude_m", 0.0), "altitude_m"),
                    tag=_check_token(tag, "shoe_tag_id") if tag else "-",
                    source=source or "simulation",
                )
            )
        assert self._proc.stdin and self._proc.stdout
        self._proc.stdin.write(f"FRAME {dt_seconds} {len(lines)}\n")
        for line in lines:
            self._proc.stdin.write(line + "\n")
        self._proc.stdin.flush()
        reply = self._proc.stdout.readline()
        if not reply:
            raise CppCoreUnavailable("radar_core_cli closed its output")
        parsed = json.loads(reply)
        if "error" in parsed:
            raise CppCoreUnavailable(f"core rejected FRAME: {parsed['error']}")
        return parsed

    def close(self) -> None:
        if self._proc.poll() is None:
            try:
                assert self._proc.stdin
                self._proc.stdin.write("QUIT\n")
                self._proc.stdin.flush()
                self._proc.wait(timeout=5)
            except (OSError, subprocess.TimeoutExpired):
                self._proc.kill()
        for stream in (self._proc.stdin, self._proc.stdout):
            if stream and not stream.closed:
                stream.close()

    def __enter__(self) -> "CppTracker":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
