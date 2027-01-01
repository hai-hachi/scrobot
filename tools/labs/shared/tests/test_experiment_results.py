"""Shared result metadata and atomic persistence contracts."""
import json
from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from tools.labs.shared.experiment_results import run_metadata, write_result


def test_metadata_and_atomic_roundtrip(tmp_path):
    meta = run_metadata("camera", "benchmark", "run1", outcome="completed",
                        created_at_utc="2026-01-01T00:00:00+00:00")
    assert meta["schema_version"] == 1
    assert meta["run_id"] == "run1"
    assert meta["outcome"] == "completed"
    path = tmp_path / "nested" / "result.json"
    payload = {"metrics": {"fps": 30}, "run_metadata": meta}
    write_result(path, payload)
    assert json.loads(path.read_text()) == payload
    with pytest.raises(TypeError):
        write_result(path, {"invalid": object()})
    assert json.loads(path.read_text()) == payload
    assert list(path.parent.iterdir()) == [path]

