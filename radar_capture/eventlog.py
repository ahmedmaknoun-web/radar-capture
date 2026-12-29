"""Persistent event / alert log for Radar Capture V3.

Events are appended as JSON Lines (one JSON object per line) so the log
survives restarts, can be tailed with standard tools, and a single
corrupt line never destroys the rest: on load, unreadable lines are
skipped and counted in :attr:`EventLog.corrupt_lines`.

The log is thread-safe.  In memory it keeps at most ``memory_limit``
most recent events for fast UI queries; the file keeps everything
(until optional size-based rotation renames it to ``<name>.1``).
"""
from __future__ import annotations

import csv
import io
import json
import threading
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

from .validation import EVENT_CATEGORIES, EVENT_LEVELS, clean_text

CSV_FIELDS = [
    "seq", "timestamp", "sim_time_s", "level", "category",
    "track_id", "kind", "classification", "distance_m", "message",
]


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class EventLog:
    """Append-only JSONL event log with filtering and export."""

    def __init__(self, path: str | Path | None = None, *,
                 memory_limit: int = 5_000,
                 max_file_bytes: int | None = 10_000_000) -> None:
        if memory_limit < 1:
            raise ValueError("memory_limit must be >= 1")
        self.path = Path(path) if path is not None else None
        self.memory_limit = memory_limit
        self.max_file_bytes = max_file_bytes
        self.corrupt_lines = 0
        self._lock = threading.Lock()
        self._events: deque[dict] = deque(maxlen=memory_limit)
        self._seq = 0
        if self.path is not None:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._load_existing()

    # -- persistence -----------------------------------------------------

    def _load_existing(self) -> None:
        assert self.path is not None
        if not self.path.exists():
            return
        try:
            lines = self.path.read_text(encoding="utf-8", errors="replace").splitlines()
        except OSError:
            return  # unreadable log file must not stop the system starting
        for line in lines:
            line = line.strip()
            if not line:
                continue
            try:
                event = json.loads(line)
                if not isinstance(event, dict) or "message" not in event:
                    raise ValueError("not an event object")
            except (json.JSONDecodeError, ValueError):
                self.corrupt_lines += 1
                continue
            self._events.append(event)
            seq = event.get("seq")
            if isinstance(seq, int) and seq > self._seq:
                self._seq = seq

    def _rotate_if_needed(self) -> None:
        if self.path is None or not self.max_file_bytes:
            return
        try:
            if self.path.exists() and self.path.stat().st_size >= self.max_file_bytes:
                self.path.replace(self.path.with_suffix(self.path.suffix + ".1"))
        except OSError:
            pass  # rotation failure must never crash the simulation

    # -- writing ----------------------------------------------------------

    def record(self, level: str, category: str, message: str, *,
               sim_time_s: float | None = None,
               track_id: str | None = None, kind: str | None = None,
               classification: str | None = None,
               distance_m: float | None = None,
               extra: dict[str, Any] | None = None) -> dict:
        """Append one event; returns the stored event dict.

        Unknown levels/categories are coerced (``info``/``system``) rather
        than raising: logging must never take the simulation down.
        """
        if level not in EVENT_LEVELS:
            level = "info"
        if category not in EVENT_CATEGORIES:
            category = "system"
        try:
            text = clean_text("message", message, allow_empty=True, max_len=2_000)
        except ValueError:
            text = str(message)[:2_000]
        with self._lock:
            self._seq += 1
            event: dict[str, Any] = {
                "seq": self._seq,
                "timestamp": _utc_now_iso(),
                "sim_time_s": (None if sim_time_s is None
                               else round(float(sim_time_s), 3)),
                "level": level,
                "category": category,
                "message": text,
                "track_id": track_id,
                "kind": kind,
                "classification": classification,
                "distance_m": (None if distance_m is None
                               else round(float(distance_m), 2)),
            }
            if extra:
                for key, value in extra.items():
                    if key not in event:
                        event[key] = value
            self._events.append(event)
            if self.path is not None:
                try:
                    self._rotate_if_needed()
                    with self.path.open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps(event, ensure_ascii=False) + "\n")
                except OSError:
                    pass  # disk full / read-only: keep running from memory
            return dict(event)

    def record_alert(self, alert: dict, *, sim_time_s: float | None = None,
                     category: str = "zone") -> dict:
        """Record an engine/jamming alert dict (``Alert.to_dict()`` shape)."""
        if not isinstance(alert, dict):
            alert = {"message": str(alert)}
        kind = alert.get("kind")
        if category == "zone" and alert.get("level") == "floor_step":
            category = "floor"
        if kind == "rf_jamming":
            category = "jamming"
        return self.record(
            str(alert.get("level", "info")), category,
            str(alert.get("message", "")),
            sim_time_s=sim_time_s,
            track_id=alert.get("track_id"), kind=kind,
            classification=alert.get("classification"),
            distance_m=alert.get("distance_m"),
        )

    # -- reading ----------------------------------------------------------

    def query(self, *, level: str | None = None, category: str | None = None,
              track_id: str | None = None, text: str | None = None,
              min_sim_time_s: float | None = None,
              limit: int = 200) -> list[dict]:
        """Most recent matching events, oldest first within the result."""
        if level is not None and level not in EVENT_LEVELS:
            raise ValueError(f"level must be one of {', '.join(EVENT_LEVELS)}")
        if category is not None and category not in EVENT_CATEGORIES:
            raise ValueError(
                f"category must be one of {', '.join(EVENT_CATEGORIES)}")
        limit = max(1, min(int(limit), 5_000))
        needle = text.lower() if text else None
        with self._lock:
            events = list(self._events)
        matched = []
        for event in events:
            if level and event.get("level") != level:
                continue
            if category and event.get("category") != category:
                continue
            if track_id and event.get("track_id") != track_id:
                continue
            if min_sim_time_s is not None:
                sim = event.get("sim_time_s")
                if sim is None or sim < min_sim_time_s:
                    continue
            if needle and needle not in str(event.get("message", "")).lower():
                continue
            matched.append(dict(event))
        return matched[-limit:]

    def __len__(self) -> int:
        with self._lock:
            return len(self._events)

    def stats(self) -> dict:
        with self._lock:
            events = list(self._events)
        by_level: dict[str, int] = {}
        by_category: dict[str, int] = {}
        for event in events:
            by_level[event.get("level", "?")] = by_level.get(event.get("level", "?"), 0) + 1
            by_category[event.get("category", "?")] = by_category.get(event.get("category", "?"), 0) + 1
        return {
            "total_in_memory": len(events),
            "last_seq": self._seq,
            "corrupt_lines_skipped": self.corrupt_lines,
            "path": str(self.path) if self.path else None,
            "by_level": by_level,
            "by_category": by_category,
        }

    # -- export -----------------------------------------------------------

    def export_json(self, events: Iterable[dict] | None = None) -> str:
        rows = list(events) if events is not None else self.query(limit=5_000)
        return json.dumps(rows, ensure_ascii=False, indent=2)

    def export_csv(self, events: Iterable[dict] | None = None) -> str:
        rows = list(events) if events is not None else self.query(limit=5_000)
        buffer = io.StringIO()
        writer = csv.DictWriter(buffer, fieldnames=CSV_FIELDS,
                                extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field, "") for field in CSV_FIELDS})
        return buffer.getvalue()

    def clear_memory(self) -> None:
        """Drop in-memory events (the JSONL file is left untouched)."""
        with self._lock:
            self._events.clear()
