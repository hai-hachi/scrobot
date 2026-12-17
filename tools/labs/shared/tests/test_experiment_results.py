"""Shared result contracts, including legacy Hub compatibility."""
import json
from pathlib import Path
import sys
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[4]))
from tools.labs.shared.experiment_results import run_metadata, write_result
from tools.labs.lab_hub.runs import Runs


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


def test_hub_reads_new_and_legacy_results(tmp_path):
    folder = tmp_path / "evaluation_results/camera_lab"
    meta = run_metadata("camera", "benchmark", "new", outcome="completed")
    write_result(folder / "new.json", {"run_metadata": meta, "fps": 30})
    write_result(folder / "old.json", {"fps": 29})
    runs = Runs(root=tmp_path, extra_root=tmp_path / "unused")
    rows = {row["name"]: row for row in runs.list("camera")}
    assert rows["new.json"]["run_metadata"] == meta
    assert rows["old.json"]["run_metadata"] is None
    assert runs.detail("camera", rows["new.json"]["id"])["run_metadata"] == meta
