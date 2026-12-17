"""Reproducible lab-only YAML snapshots and reviewed restoration.

No production write path exists here.  This deliberately does not impersonate
lab validators or silently apply a snapshot to a live ROS/Gazebo session.
"""
from __future__ import annotations
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile
import threading
from datetime import datetime, timezone

import yaml
from tools.labs.shared.lab_configs import FILES, CONFIG_DIR
from tools.labs.shared.sim_speed import LABS as SPEED_LABS, validate as validate_speed
from .catalog import ROOT

REGISTRY = dict(FILES)
REGISTRY['nav2_scene'] = CONFIG_DIR / 'nav2_scene.yaml'
REGISTRY['simulation_speed'] = CONFIG_DIR / 'simulation_speed.yaml'
MAX_YAML = 1024 * 1024


def digest(data: bytes | None) -> str | None:
    return hashlib.sha256(data).hexdigest() if data is not None else None


def checked_yaml(key, payload: bytes):
    if len(payload) > MAX_YAML:
        raise ValueError(f'{key} settings exceed 1 MiB')
    doc = yaml.safe_load(payload)
    if not isinstance(doc, dict):
        raise ValueError(f'{key} must be a YAML mapping')
    if key == 'lighting':
        if set(doc) != {'lights', 'colors', 'venue'}:
            raise ValueError('Invalid legacy Lighting YAML sections')
    else:
        if set(doc) != {'schema_version', 'lab', 'settings'} or doc.get('schema_version') != 1 or doc.get('lab') != key or not isinstance(doc.get('settings'), dict):
            raise ValueError(f'Invalid {key} lab YAML schema')
        if key == 'simulation_speed':
            for name, value in doc['settings'].items():
                if name not in SPEED_LABS:
                    raise ValueError('Unknown speed cap key')
                validate_speed(value)
    return doc


class Profiles:
    def __init__(self, root: Path | None = None, results: Path | None = None):
        self.root = Path(root or ROOT)
        self.files = {k: self.root / path.relative_to(ROOT) for k, path in REGISTRY.items()}
        self.results = Path(results or (self.root / 'evaluation_results/lab_hub'))
        self.dir = self.results / 'profiles'
        self.backups = self.results / 'config_backups'
        self.lock = threading.RLock()

    def inventory(self):
        items = []
        for key, path in self.files.items():
            data = path.read_bytes() if path.is_file() else None
            error = ''
            if data is not None:
                try:
                    checked_yaml(key, data)
                except (ValueError, yaml.YAMLError, UnicodeDecodeError) as exc:
                    error = str(exc)
            items.append({'key': key, 'path': str(path.relative_to(self.root)),
                          'saved': data is not None, 'sha256': digest(data),
                          'size': len(data) if data is not None else 0,
                          'valid': not bool(error), 'error': error,
                          'modified_at': path.stat().st_mtime if data is not None else None})
        return items

    def capture(self, name: str):
        name = name.strip()
        if not 1 <= len(name) <= 60 or any(ord(ch) < 32 for ch in name):
            raise ValueError('Profile name must be 1–60 printable characters')
        with self.lock:
            files = {}
            for key, path in self.files.items():
                if not path.is_file():
                    continue
                data = path.read_bytes()
                checked_yaml(key, data)
                files[key] = {'sha256': digest(data), 'text': data.decode('utf-8')}
            if not files:
                raise ValueError('No saved lab YAMLs to capture')
            stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
            identifier = f'{stamp}_{os.urandom(3).hex()}'
            doc = {'schema_version': 1, 'id': identifier, 'name': name,
                   'created_at': stamp, 'files': files,
                   'note': 'Lab-only snapshot. Never applied to production automatically.'}
            self.dir.mkdir(parents=True, exist_ok=True)
            _atomic(self.dir / f'{identifier}.json', json.dumps(doc, indent=2).encode())
            return {'id': identifier, 'name': name, 'created_at': stamp, 'count': len(files)}

    def _load(self, identifier):
        if not isinstance(identifier, str) or not re.fullmatch(r'\d{8}T\d{12}Z_[0-9a-f]{6}', identifier):
            raise ValueError('Invalid profile identifier')
        path = self.dir / f'{identifier}.json'
        if not path.is_file():
            raise FileNotFoundError('Profile not found')
        doc = json.loads(path.read_text())
        if doc.get('schema_version') != 1 or doc.get('id') != identifier or not isinstance(doc.get('files'), dict):
            raise ValueError('Invalid profile schema')
        return doc

    def list(self):
        if not self.dir.exists():
            return []
        result = []
        for file in sorted(self.dir.glob('*.json'), reverse=True)[:100]:
            try:
                data = self._load(file.stem)
                result.append({'id': data['id'], 'name': data['name'],
                               'created_at': data['created_at'], 'count': len(data['files'])})
            except (ValueError, OSError, json.JSONDecodeError):
                continue
        return result

    def diff(self, identifier):
        doc = self._load(identifier)
        changes = []
        for key, item in doc['files'].items():
            if key not in self.files:
                continue
            text = item.get('text')
            if not isinstance(text, str):
                raise ValueError('Invalid profile file content')
            payload = text.encode('utf-8')
            checked_yaml(key, payload)
            if digest(payload) != item.get('sha256'):
                raise ValueError('Profile checksum mismatch')
            path = self.files[key]
            current = path.read_bytes() if path.is_file() else None
            changes.append({'key': key, 'current_sha256': digest(current),
                            'profile_sha256': digest(payload), 'changed': current != payload,
                            'exists': current is not None})
        return {'id': identifier, 'name': doc['name'], 'changes': changes,
                'warning': 'Apply changes saved Lab YAML only. Stop the session first; production and installed ROS configs remain untouched.'}

    def apply(self, identifier: str, keys: list[str], expected: dict, *, confirm=False, session_running=False):
        if not confirm:
            raise ValueError('Explicit apply confirmation is required')
        if session_running:
            raise ValueError('Stop the managed lab session before applying profiles')
        if not isinstance(keys, list) or not keys or len(keys) > len(self.files) or len(keys) != len(set(keys)):
            raise ValueError('Select one or more distinct lab files')
        with self.lock:
            doc = self._load(identifier)
            payloads = {}
            for key in keys:
                if key not in self.files or key not in doc['files']:
                    raise ValueError(f'Unknown profile entry: {key}')
                item = doc['files'][key]
                data = item['text'].encode('utf-8')
                checked_yaml(key, data)
                if digest(data) != item['sha256']:
                    raise ValueError('Profile checksum mismatch')
                path = self.files[key]
                current = path.read_bytes() if path.exists() else None
                if not isinstance(expected, dict) or key not in expected or expected[key] != digest(current):
                    raise ValueError(f'{key} changed since preview; refresh diff')
                payloads[key] = (path, current, data)
            stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
            backup_dir = self.backups / stamp
            backup_dir.mkdir(parents=True, exist_ok=False)
            # Back up every existing destination before the first overwrite.
            for key, (_, current, _) in payloads.items():
                if current is not None:
                    _atomic(backup_dir / f'{key}.yaml', current)
            applied = []
            try:
                for key, (path, _, payload) in payloads.items():
                    _atomic(path, payload)
                    applied.append(key)
            except OSError:
                for key in reversed(applied):
                    path, current, _ = payloads[key]
                    if current is None:
                        path.unlink(missing_ok=True)
                    else:
                        _atomic(path, current)
                raise
            return {'applied': applied, 'backup': str(backup_dir.relative_to(self.root)),
                    'restart_required': True, 'production_modified': False}


def _atomic(path: Path, data: bytes):
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = None
    try:
        with tempfile.NamedTemporaryFile('wb', dir=path.parent, prefix='.scrobot_hub_', delete=False) as stream:
            temp = Path(stream.name)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        if path.exists():
            os.chmod(temp, path.stat().st_mode & 0o777)
        os.replace(temp, path)
        temp = None
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
