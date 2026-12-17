#!/usr/bin/env python3
"""Validate any shuttlecock YOLO model and print the main metrics."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from shared.experiment_results import run_metadata, write_result
import shutil
import time

from ultralytics import YOLO


REPO_ROOT = Path(__file__).resolve().parent.parent


def repo_path(value: str) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else REPO_ROOT / path


def resolve_model(value: str) -> Path:
    if value == "latest":
        pointer = REPO_ROOT / "artifacts/latest_model.txt"
        if pointer.is_file():
            candidate = Path(pointer.read_text().strip()).expanduser()
            if candidate.is_file():
                return candidate

        models_dir = REPO_ROOT / "artifacts/models"
        candidates = sorted(
            models_dir.glob("*.pt"),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        ) if models_dir.is_dir() else []
        if candidates:
            return candidates[0]

        runs_dir = REPO_ROOT / "runs/detect"
        run_candidates = sorted(
            runs_dir.glob("*/weights/best.pt"),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        ) if runs_dir.is_dir() else []
        if run_candidates:
            return run_candidates[0]

        raise FileNotFoundError(
            "No trained model found under artifacts/models or runs/detect."
        )

    direct = repo_path(value)
    if direct.is_file():
        return direct

    run_candidate = REPO_ROOT / "runs/detect" / value / "weights/best.pt"
    if run_candidate.is_file():
        return run_candidate

    artifact_candidate = REPO_ROOT / "artifacts/models" / f"{value}.pt"
    if artifact_candidate.is_file():
        return artifact_candidate

    available = []
    models_dir = REPO_ROOT / "artifacts/models"
    runs_dir = REPO_ROOT / "runs/detect"

    if models_dir.is_dir():
        available.extend(str(p.relative_to(REPO_ROOT)) for p in sorted(models_dir.glob("*.pt")))
    if runs_dir.is_dir():
        available.extend(
            str(p.relative_to(REPO_ROOT))
            for p in sorted(runs_dir.glob("*/weights/best.pt"))
        )

    message = [f"Model not found: {value}"]
    if available:
        message.append("Available trained models:")
        message.extend(f"  - {p}" for p in available)
    raise FileNotFoundError("\n".join(message))


def main() -> None:
    p = argparse.ArgumentParser(description="Validate a shuttlecock detector.")
    p.add_argument("model", nargs="?", default="latest")
    p.add_argument(
        "--data",
        default="dataset/gazebo_scrobot_simple/data.yaml",
    )
    p.add_argument("--device", default="0")
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--batch", type=int, default=16)
    p.add_argument("--split", choices=["val", "test"], default="val")
    p.add_argument("--metrics-json", default=None,
                   help="Write a machine-readable YOLO Lab metrics report")
    p.add_argument("--plots-dir", default=None,
                   help="Specific directory for Ultralytics confusion matrices and curves")
    args = p.parse_args()

    model_path = resolve_model(args.model)
    data_path = repo_path(args.data)

    if not data_path.is_file():
        raise FileNotFoundError(f"Dataset YAML not found: {data_path}")

    print(f"Model   : {model_path}")
    print(f"Dataset : {data_path}")

    model = YOLO(str(model_path))
    validation_options = {
        "data": str(data_path), "split": args.split, "device": args.device,
        "imgsz": args.imgsz, "batch": args.batch,
        "verbose": True, "plots": True,
    }
    requested_plots_dir = None
    if args.plots_dir:
        requested_plots_dir = Path(args.plots_dir).expanduser().resolve()
        requested_plots_dir.mkdir(parents=True, exist_ok=True)
        validation_options.update(
            project=str(requested_plots_dir.parent),
            name=requested_plots_dir.name,
            exist_ok=True,
        )
    metrics = model.val(**validation_options)
    actual_plots_dir = Path(
        getattr(metrics, "save_dir", None) or
        requested_plots_dir or Path("runs/detect/val")
    )
    # Only report genuinely generated files; do not invent model curves.
    plot_candidates = {
        "confusion": "confusion_matrix.png",
        "confusion_normalized": "confusion_matrix_normalized.png",
        "pr": "BoxPR_curve.png",
        "f1": "BoxF1_curve.png",
        "precision": "BoxP_curve.png",
        "recall": "BoxR_curve.png",
    }
    if (requested_plots_dir is not None
            and actual_plots_dir.resolve() != requested_plots_dir.resolve()):
        # Ultralytics versions can choose an incremented save directory.
        # Copy only genuine plots into the Lab's stable per-model location.
        for filename in plot_candidates.values():
            source = actual_plots_dir / filename
            if source.is_file():
                shutil.copy2(source, requested_plots_dir / filename)
        actual_plots_dir = requested_plots_dir
    plot_files = {
        key: filename for key, filename in plot_candidates.items()
        if (actual_plots_dir / filename).is_file()
    }

    print("\n" + "=" * 64)
    print(f"VALIDATION RESULT: {model_path}")
    print(f"Split            : {args.split}")
    print("=" * 64)
    print(f"Precision        : {metrics.box.mp:.4f}")
    print(f"Recall           : {metrics.box.mr:.4f}")
    print(f"mAP@50           : {metrics.box.map50:.4f}")
    print(f"mAP@75           : {metrics.box.map75:.4f}")
    print(f"mAP@50-95        : {metrics.box.map:.4f}")
    print(f"Fitness          : {metrics.box.fitness():.4f}")
    if getattr(metrics, "speed", None):
        print("\nSpeed (ms/image)")
        for key, value in metrics.speed.items():
            print(f"  {key:<12}: {value:.2f}")
    print("=" * 64)
    if args.metrics_json:
        output=Path(args.metrics_json)
        output.parent.mkdir(parents=True,exist_ok=True)
        payload={"model":str(model_path.resolve()),"dataset":str(data_path.resolve()),
                 "split":args.split,"imgsz":args.imgsz,"batch":args.batch,
                 "precision":float(metrics.box.mp),
                 "recall":float(metrics.box.mr),"map50":float(metrics.box.map50),
                 "map75":float(metrics.box.map75),"map5095":float(metrics.box.map),
                 "speed_ms":dict(getattr(metrics,"speed",None) or {}),
                 "updated_wall":time.time(),
                 "plots":plot_files}
        payload["run_metadata"] = run_metadata("yolo", "model_validation", output.stem, outcome="completed")
        write_result(output, payload)
        print(f"YOLO Lab metrics JSON: {output}")


if __name__ == "__main__":
    main()
