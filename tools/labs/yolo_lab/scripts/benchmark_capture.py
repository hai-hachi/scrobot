#!/usr/bin/env python3
"""Compare two YOLO capture runs made at different Gazebo RTF caps.

The comparison is valid only when both runs used the exact same camera profile,
YOLO scene settings and serialized shuttle layout.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def load_run(dataset):
    root = Path(dataset).expanduser().resolve()
    summary_path = root / "dataset_summary.json"
    if not summary_path.is_file():
        raise FileNotFoundError(f"Missing capture summary: {summary_path}")
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    config = summary.get("run_config")
    if not isinstance(config, dict):
        raise ValueError(f"{root} has no capture benchmark metadata")
    return root, summary, config


def _signature(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"))


def compare_runs(first, second):
    first_root, first_summary, first_config = load_run(first)
    second_root, second_summary, second_config = load_run(second)

    for key in ("camera", "scene_yolo", "shuttle_layout_sha256"):
        if not first_config.get(key) or not second_config.get(key):
            raise ValueError(f"Cannot verify benchmark parity: {key} is missing")
        if _signature(first_config[key]) != _signature(second_config[key]):
            raise ValueError(
                f"Benchmark runs are not comparable: {key} differs")

    first_rtf = float(first_config.get("simulation_rtf_cap", 0.0))
    second_rtf = float(second_config.get("simulation_rtf_cap", 0.0))
    if first_rtf <= 0 or second_rtf <= 0 or first_rtf == second_rtf:
        raise ValueError("The two runs must use different valid RTF caps")

    def metrics(summary):
        timings = summary.get("timing_summary_ms", {})
        return {
            "rtf_cap": summary["run_config"]["simulation_rtf_cap"],
            "saved_images": int(summary.get("saved_this_run", 0)),
            "attempts": int(summary.get("capture_attempts", 0)),
            "yield_rate": float(summary.get("capture_yield_rate", 0.0)),
            "wall_duration_s": float(summary.get("wall_duration_s", 0.0)),
            "images_per_wall_second": float(
                summary.get("images_per_wall_second", 0.0)),
            "outcomes": summary.get("capture_outcomes", {}),
            "timings_ms": {
                stage: {
                    "mean": values.get("mean", 0.0),
                    "p50": values.get("p50", 0.0),
                    "p95": values.get("p95", 0.0),
                }
                for stage, values in timings.items()
            },
        }

    first_metrics = metrics(first_summary)
    second_metrics = metrics(second_summary)
    faster = max(first_metrics, second_metrics,
                 key=lambda item: item["images_per_wall_second"])
    slower_rate = min(
        first_metrics["images_per_wall_second"],
        second_metrics["images_per_wall_second"])
    speedup = (
        faster["images_per_wall_second"] / slower_rate
        if slower_rate > 0 else None)

    return {
        "comparison": "same-camera-same-scene-same-shuttle-layout",
        "layout_sha256": first_config["shuttle_layout_sha256"],
        "first_dataset": str(first_root),
        "second_dataset": str(second_root),
        "first": first_metrics,
        "second": second_metrics,
        "faster_rtf_cap": faster["rtf_cap"],
        "throughput_speedup": speedup,
    }


def main():
    parser = argparse.ArgumentParser(
        description="Compare two capture runs with identical scene inputs.")
    parser.add_argument("first_dataset", help="First dataset folder")
    parser.add_argument("second_dataset", help="Second dataset folder")
    parser.add_argument("--output", help="Optional JSON report destination")
    args = parser.parse_args()

    report = compare_runs(args.first_dataset, args.second_dataset)
    rendered = json.dumps(report, indent=2, sort_keys=True)
    print(rendered)
    if args.output:
        target = Path(args.output).expanduser().resolve()
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + ".tmp")
        temporary.write_text(rendered + "\n", encoding="utf-8")
        temporary.replace(target)
        print(f"Report written to {target}")


if __name__ == "__main__":
    main()
