"""Shared input validation for Radar Capture V3.

Every public entry point (engine, scenarios, HTTP API) funnels untrusted
values through these helpers so bad data raises a clear ``ValueError``
instead of crashing the process or silently corrupting state.  Booleans
are rejected where numbers are expected (``True`` is not a coordinate),
and NaN / infinity are never accepted.
"""
from __future__ import annotations

import math
from typing import Any, Iterable

TRACK_KINDS = ("plane", "drone", "car", "person")
EVENT_LEVELS = ("info", "detected", "warning", "critical", "floor_step", "error")
EVENT_CATEGORIES = (
    "system", "track", "zone", "floor", "jamming", "scenario", "control",
)

# Generous physical bounds: far beyond the 4 km site, far below overflow.
MAX_COORD_M = 1_000_000.0
MAX_SPEED_MPS = 1_000.0          # ~ Mach 3; faster is a data error here
MAX_ALTITUDE_M = 30_000.0
MAX_DT_SECONDS = 3_600.0
MAX_PRESSURE = 10.0
MAX_TEXT_LEN = 500


def finite_float(name: str, value: Any, lo: float, hi: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number, got {type(value).__name__}")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite, got {value!r}")
    if not lo <= result <= hi:
        raise ValueError(f"{name} must be within [{lo}, {hi}], got {result}")
    return result


def bounded_int(name: str, value: Any, lo: int, hi: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an int, got {type(value).__name__}")
    if not lo <= value <= hi:
        raise ValueError(f"{name} must be within [{lo}, {hi}], got {value}")
    return value


def clean_text(name: str, value: Any, *, allow_empty: bool = False,
               max_len: int = MAX_TEXT_LEN) -> str:
    if not isinstance(value, str):
        raise ValueError(f"{name} must be a string, got {type(value).__name__}")
    text = value.strip()
    if not text and not allow_empty:
        raise ValueError(f"{name} must not be empty")
    if len(text) > max_len:
        raise ValueError(f"{name} must be at most {max_len} characters")
    if any(ord(ch) < 32 and ch not in "\t" for ch in text):
        raise ValueError(f"{name} contains control characters")
    return text


def optional_text(name: str, value: Any) -> str | None:
    if value is None:
        return None
    return clean_text(name, value)


def track_kind(value: Any) -> str:
    if value not in TRACK_KINDS:
        raise ValueError(
            f"kind must be one of {', '.join(TRACK_KINDS)}, got {value!r}")
    return str(value)


def coordinate(name: str, value: Any) -> float:
    return finite_float(name, value, -MAX_COORD_M, MAX_COORD_M)


def velocity(name: str, value: Any) -> float:
    return finite_float(name, value, -MAX_SPEED_MPS, MAX_SPEED_MPS)


def dt_seconds(value: Any, *, allow_zero: bool = True) -> float:
    lo = 0.0 if allow_zero else 1e-9
    return finite_float("dt_seconds", value, lo, MAX_DT_SECONDS)


def string_list(name: str, value: Any) -> list[str]:
    if isinstance(value, (str, bytes)) or not isinstance(value, Iterable):
        raise ValueError(f"{name} must be a list of strings")
    items = [clean_text(f"{name}[]", item) for item in value]
    if len(items) > 10_000:
        raise ValueError(f"{name} must contain at most 10000 entries")
    return items


def require_mapping(name: str, value: Any) -> dict:
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be an object, got {type(value).__name__}")
    return value
