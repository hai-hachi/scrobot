"""Common additive experiment metadata; owning labs retain their result schemas."""
from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
import json
import os
import tempfile


def run_metadata(lab, kind, run_id, *, outcome, created_at_utc=None):
    return {
        "schema_version": 1,
        "lab": lab,
        "kind": kind,
        "run_id": run_id,
        "outcome": outcome,
        "created_at_utc": created_at_utc or datetime.now(timezone.utc).isoformat(),
    }


def write_result(path, payload):
    """Atomically publish a complete JSON result in its existing location."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8",
                                         dir=path.parent, suffix=".tmp",
                                         delete=False) as stream:
            temp = Path(stream.name)
            json.dump(payload, stream, indent=2)
            stream.write("\n")
        os.replace(temp, path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
