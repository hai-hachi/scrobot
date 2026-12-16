"""Read-only, bounded index over existing lab results.

This does not redefine RMSE, ISE or controller scorecards. The owning lab's
results inspector remains authoritative for metric and phase definitions.
"""
from __future__ import annotations
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path

from .catalog import BY_KEY, ROOT

ALLOWED = {'.json', '.csv', '.yaml', '.yml'}
MAX_PREVIEW = 128 * 1024


class Runs:
    def __init__(self, root: Path | None = None, extra_root: Path | None = None):
        self.root = Path(root or ROOT)
        self.results = self.root / 'evaluation_results'
        self.extra = Path(extra_root) if extra_root is not None else Path.home() / 'scrobot_ws/evaluation_results'

    def _bases(self, lab):
        if lab not in BY_KEY:
            raise ValueError('Unknown lab')
        bases = [self.results / lab]
        if lab == 'nav2':
            bases = [self.results / 'nav2_lab']
        if lab in ('lighting', 'mobility', 'odometry'):
            bases.append(self.extra / (lab + '_lab'))
        if lab != 'nav2':
            bases.insert(0, self.results / (lab + '_lab'))
        return list(dict.fromkeys(bases))

    def _scan(self, lab, max_per_root=150):
        seen = set()
        for base in self._bases(lab):
            if not base.is_dir():
                continue
            count = 0
            for path in base.rglob('*'):
                if count >= max_per_root:
                    break
                if path.is_symlink() or not path.is_file() or path.suffix.lower() not in ALLOWED:
                    continue
                # Results, not generated dataset annotations or massive images.
                if any(part in ('datasets','_active','models','backups','published_backups','config_backups') for part in path.relative_to(base).parts):
                    continue
                try:
                    stat = path.stat()
                    resolved = path.resolve()
                except OSError:
                    continue
                if resolved in seen or stat.st_size > 12 * 1024 * 1024:
                    continue
                seen.add(resolved)
                count += 1
                identifier = hashlib.sha256(str(resolved).encode('utf-8')).hexdigest()[:24]
                yield {'id': identifier, 'lab': lab, 'name': path.name,
                       'relative': str(path.relative_to(base)),
                       'type': path.suffix.lower()[1:], 'size': stat.st_size,
                       'modified_at': stat.st_mtime, '_file': path}

    @staticmethod
    def _metadata(item):
        # Keep index reads bounded; legacy and large results remain accessible.
        if item["type"] != "json" or item["size"] > MAX_PREVIEW:
            return None
        try:
            payload = json.loads(item["_file"].read_text(encoding="utf-8"))
            metadata = payload.get("run_metadata") if isinstance(payload, dict) else None
            return metadata if isinstance(metadata, dict) else None
        except (OSError, ValueError):
            return None

    def list(self, lab=None, limit=100):
        if lab is not None and lab not in BY_KEY:
            raise ValueError('Unknown lab')
        if not isinstance(limit, int) or not 1 <= limit <= 200:
            raise ValueError('Limit must be 1–200')
        rows = [row for key in ([lab] if lab else BY_KEY) for row in self._scan(key)]
        rows.sort(key=lambda item: item['modified_at'], reverse=True)
        return [{**{key: val for key, val in item.items() if key != '_file'},
                 'run_metadata': self._metadata(item)} for item in rows[:limit]]

    def detail(self, lab, identifier):
        if not isinstance(identifier, str) or len(identifier) != 24 or any(c not in '0123456789abcdef' for c in identifier):
            raise ValueError('Invalid result identifier')
        for item in self._scan(lab):
            if item['id'] != identifier:
                continue
            path = item['_file']
            if item['size'] > MAX_PREVIEW:
                preview = {'note': 'Large result; use the owning lab inspector', 'size': item['size']}
            else:
                raw = path.read_text(encoding='utf-8', errors='replace')
                if item['type'] == 'json':
                    try:
                        payload = json.loads(raw)
                        preview = summarize(payload)
                    except json.JSONDecodeError:
                        preview = {'text': raw[:4000], 'warning': 'Invalid JSON'}
                else:
                    preview = {'text': raw[:4000]}
            result = {key: val for key, val in item.items() if key != '_file'}
            result['run_metadata'] = self._metadata(item)
            result['preview'] = preview
            result['note'] = 'Metrics are defined by the owning lab; do not compare unlike RMSE or timebases.'
            return result
        raise FileNotFoundError('Result not found')


def summarize(obj):
    """Avoid sending massive image/base64 arrays or samples to the Hub UI."""
    if isinstance(obj, dict):
        out = {}
        for key, value in list(obj.items())[:65]:
            if key in ('samples', 'frames', 'images', 'trace', 'trajectory', 'points', 'detections'):
                out[key] = f'{len(value)} items (inspect in owning lab)' if hasattr(value, '__len__') else 'available'
            elif isinstance(value, (list, tuple)) and len(value) > 15:
                out[key] = f'{len(value)} items'
            elif isinstance(value, dict):
                out[key] = summarize(value)
            elif isinstance(value, (str, int, float, bool)) or value is None:
                out[key] = value if not isinstance(value, str) else value[:500]
            else:
                out[key] = value[:15] if isinstance(value, list) else str(type(value).__name__)
        return out
    if isinstance(obj, list):
        return {'items': len(obj), 'first': obj[:3]}
    return {'value': obj}
