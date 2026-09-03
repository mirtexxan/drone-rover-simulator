"""
timing_profiler.py — Logging leggero dei tempi del simulatore.

Scrive record JSONL append-only per il profiling temporaneo del backend.
La feature e disattivabile via flag env, cosi da non toccare il flusso normale.
"""

from __future__ import annotations

import json
import os
from datetime import datetime, timezone


class TimingProfiler:
    """Scrive eventi di timing su file JSONL."""

    def __init__(self, enabled: bool, output_path: str | None):
        self.enabled = enabled
        self.output_path = None
        self._stream = None

        if not self.enabled:
            return

        if not output_path:
            raise ValueError("TimingProfiler richiede output_path quando enabled=True")

        self.output_path = os.path.abspath(self._resolve_output_path(output_path))

        output_dir = os.path.dirname(self.output_path)
        if output_dir:
            os.makedirs(output_dir, exist_ok=True)
        self._stream = open(self.output_path, "w", encoding="utf-8", buffering=1)

    @staticmethod
    def _resolve_output_path(output_path: str) -> str:
        timestamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        normalized = os.path.abspath(output_path)

        if os.path.isdir(normalized):
            return os.path.join(normalized, f"sim_timing_{timestamp}.jsonl")

        base_name = os.path.basename(normalized)
        root, ext = os.path.splitext(base_name)
        if not ext:
            return os.path.join(normalized, f"sim_timing_{timestamp}.jsonl")

        directory = os.path.dirname(normalized)
        return os.path.join(directory, f"{root}_{timestamp}{ext}")

    def log_event(self, event_type: str, data: dict):
        if not self.enabled or self._stream is None:
            return

        record = {
            "ts": datetime.now(timezone.utc).isoformat(),
            "event": event_type,
            **data,
        }
        self._stream.write(json.dumps(record, ensure_ascii=True) + "\n")

    def close(self):
        if self._stream is not None:
            self._stream.close()
            self._stream = None