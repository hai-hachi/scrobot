"""Explicit YOLO Lab -> production detector model publication.

The selected checkpoint is copied to a stable, machine-local production
artifact and the production detector YAML is updated to point at that copy.
The production YAML is part of the ROS package, so a workspace rebuild and
simulation restart are required before the new model is loaded.
"""
from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
PRODUCTION_CONFIG = ROOT / "src/scrobot_perception/config/yolo_shuttle_detector.yaml"
PUBLISHED_MODEL = ROOT / "evaluation_results/yolo_lab/production/shuttle_yolo.pt"
PUBLISHED_METADATA = PUBLISHED_MODEL.with_name("published_model.json")
BACKUPS = ROOT / "evaluation_results/yolo_lab/published_model_backups"


def _replace_model_path(content: str, model_path: str) -> str:
    """Replace exactly one production model_path scalar and preserve comments."""
    replacement = json.dumps(str(model_path), ensure_ascii=False)
    pattern = re.compile(
        r"""(?m)^([ \t]*model_path:[ \t]*)(?:"[^"\r\n]*"|'[^'\r\n]*'|[^#\r\n]*)([ \t]*(?:#.*)?)$"""
    )
    updated, count = pattern.subn(
        lambda match: match.group(1) + replacement + match.group(2),
        content,
    )
    if count != 1:
        raise ValueError(
            f"Expected exactly one production model_path setting, found {count}"
        )
    parsed = yaml.safe_load(updated)
    try:
        actual = parsed["yolo_shuttle_detector"]["ros__parameters"]["model_path"]
    except (TypeError, KeyError) as exc:
        raise ValueError("Production detector YAML has an unexpected structure") from exc
    if actual != str(model_path):
        raise ValueError("Updated production model_path failed YAML verification")
    return updated


def _atomic_write(destination: Path, content: bytes) -> None:
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb", dir=destination.parent,
            prefix=".yolo_publish_", suffix=".tmp", delete=False,
        ) as output:
            temporary = Path(output.name)
            output.write(content)
            output.flush()
            os.fsync(output.fileno())
        if destination.exists():
            os.chmod(temporary, destination.stat().st_mode & 0o777)
        os.replace(temporary, destination)
        temporary = None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _atomic_copy(source: Path, destination: Path) -> None:
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb", dir=destination.parent,
            prefix=".yolo_model_", suffix=".pt.tmp", delete=False,
        ) as output:
            temporary = Path(output.name)
        shutil.copy2(source, temporary)
        with temporary.open("rb") as copied:
            os.fsync(copied.fileno())
        os.replace(temporary, destination)
        temporary = None
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def publish(
    source_model,
    source_id,
    production_config=PRODUCTION_CONFIG,
    destination=PUBLISHED_MODEL,
    backups_dir=BACKUPS,
    metadata_path=PUBLISHED_METADATA,
):
    """Publish one selected checkpoint with byte-exact rollback backups."""
    source_input = Path(source_model).expanduser()
    if source_input.is_symlink() or not source_input.is_file():
        raise ValueError("Selected model must be a regular, existing checkpoint")
    source = source_input.resolve()
    if source.suffix.lower() != ".pt" or source.stat().st_size <= 0:
        raise ValueError("Selected model must be a non-empty .pt checkpoint")
    if not isinstance(source_id, str) or not source_id.strip():
        raise ValueError("Select a model from the YOLO Lab model list")

    config_path = Path(production_config)
    target = Path(destination)
    metadata = Path(metadata_path)
    if source == target.resolve():
        raise ValueError("The selected model is already the production copy")
    if target.is_symlink() or metadata.is_symlink() or config_path.is_symlink():
        raise ValueError("Refusing to publish through a symbolic link")
    if target.exists() and not target.is_file():
        raise ValueError("Production model destination is not a regular file")
    if metadata.exists() and not metadata.is_file():
        raise ValueError("Production model metadata path is not a regular file")
    if not config_path.is_file():
        raise FileNotFoundError(
            f"Production detector YAML was not found: {config_path}"
        )

    original_config = config_path.read_bytes()
    original_model = target.read_bytes() if target.is_file() else None
    original_metadata = metadata.read_bytes() if metadata.is_file() else None
    updated_config = _replace_model_path(
        original_config.decode("utf-8"),
        str(target.resolve()),
    ).encode("utf-8")
    source_hash = _sha256(source)

    model_matches = (
        original_model is not None
        and hashlib.sha256(original_model).hexdigest() == source_hash
    )
    config_matches = original_config == updated_config
    metadata_payload = {
        "source_model": source_id,
        "published_model": str(target.resolve()),
        "sha256": source_hash,
        "size_bytes": source.stat().st_size,
        "published_at_utc": datetime.now(timezone.utc).isoformat(),
    }
    updated_metadata = (
        json.dumps(metadata_payload, indent=2, sort_keys=True) + "\n"
    ).encode("utf-8")
    metadata_matches = original_metadata == updated_metadata

    if model_matches and config_matches:
        if not metadata_matches:
            _atomic_write(metadata, updated_metadata)
        return {
            "published": True,
            "changed": not metadata_matches,
            **metadata_payload,
            "production_config": str(config_path),
            "backup": None,
            "rebuild_required": False,
            "restart_required": True,
        }

    backup_root = Path(backups_dir)
    backup_root.mkdir(parents=True, exist_ok=True)
    backup_dir = backup_root / datetime.now(timezone.utc).strftime(
        "%Y%m%dT%H%M%S%fZ"
    )
    backup_dir.mkdir(parents=True, exist_ok=False)
    (backup_dir / config_path.name).write_bytes(original_config)
    if original_model is not None:
        (backup_dir / target.name).write_bytes(original_model)
    if original_metadata is not None:
        (backup_dir / metadata.name).write_bytes(original_metadata)

    try:
        if not model_matches:
            _atomic_copy(source, target)
        if not config_matches:
            _atomic_write(config_path, updated_config)
        _atomic_write(metadata, updated_metadata)

        if _sha256(target) != source_hash:
            raise RuntimeError("Published checkpoint hash does not match the selected model")
        if config_path.read_bytes() != updated_config:
            raise RuntimeError("Published detector YAML failed byte verification")
        parsed = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        published_path = parsed["yolo_shuttle_detector"]["ros__parameters"]["model_path"]
        if published_path != str(target.resolve()) or not Path(published_path).is_file():
            raise RuntimeError("Production detector YAML points to an unavailable checkpoint")
    except Exception:
        if original_model is None:
            target.unlink(missing_ok=True)
        else:
            _atomic_write(target, original_model)
        _atomic_write(config_path, original_config)
        if original_metadata is None:
            metadata.unlink(missing_ok=True)
        else:
            _atomic_write(metadata, original_metadata)
        raise

    return {
        "published": True,
        "changed": True,
        **metadata_payload,
        "production_config": str(config_path),
        "backup": str(backup_dir),
        "rebuild_required": True,
        "restart_required": True,
    }


def status(production_config=PRODUCTION_CONFIG, metadata_path=PUBLISHED_METADATA):
    """Return the currently configured model without mutating production files."""
    try:
        config = yaml.safe_load(Path(production_config).read_text(encoding="utf-8"))
        model_path = str(
            config["yolo_shuttle_detector"]["ros__parameters"].get("model_path", "")
        ).strip()
        info = {}
        meta = Path(metadata_path)
        if meta.is_file() and not meta.is_symlink():
            loaded = json.loads(meta.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                info = loaded
        path = Path(model_path).expanduser() if model_path else None
        return {
            "configured": bool(model_path),
            "available": bool(path and path.is_file() and not path.is_symlink()),
            "source_model": info.get("source_model"),
            "model_path": model_path or None,
            "sha256": info.get("sha256"),
            "error": None,
        }
    except (OSError, ValueError, TypeError, KeyError) as exc:
        return {
            "configured": False,
            "available": False,
            "source_model": None,
            "model_path": None,
            "sha256": None,
            "error": str(exc),
        }
