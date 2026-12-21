"""Exclusive, owned subprocess sessions for the Lab Hub.

No user-provided commands, ports or file paths.  The Hub never attaches to or
kills a pre-existing server.  A browser opening a lab is not a run command.
"""
from __future__ import annotations
from dataclasses import dataclass
from datetime import datetime, timezone
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Callable

from .catalog import BY_KEY, ROOT
from tools.labs.shared.processes import signal_group

class Busy(RuntimeError):
    pass

def child_environment() -> dict[str, str]:
    """Provide package roots shared by Hub-launched standalone lab servers.

    Several servers use package-qualified imports such as
    lighting_lab.backend.runtime while others import from tools.labs.
    Direct script execution sets sys.path[0] to the server directory, not the
    repository's tools/labs parent, so both roots must be explicit.
    """
    env = os.environ.copy()
    required = [str(ROOT / 'tools' / 'labs'), str(ROOT)]
    existing = [item for item in env.get('PYTHONPATH', '').split(os.pathsep)
                if item]
    merged = []
    for item in required + existing:
        if item not in merged:
            merged.append(item)
    env['PYTHONPATH'] = os.pathsep.join(merged)
    return env


def port_ready(port: int) -> bool:
    try:
        with socket.create_connection(('127.0.0.1', port), timeout=0.15):
            return True
    except OSError:
        return False

@dataclass
class Session:
    lab: str
    process: subprocess.Popen
    log_path: Path
    started: float
    opened: str

class Runtime:
    def __init__(self, logs: Path, *, python: str | None = None,
                 spawn: Callable[..., subprocess.Popen] = subprocess.Popen,
                 probe: Callable[[int], bool] = port_ready):
        self.logs = Path(logs)
        self.python = python or sys.executable
        self.spawn = spawn
        self.probe = probe
        self.lock = threading.RLock()
        self.current: Session | None = None
        self.last_error = ''
        self.last_log: Path | None = None

    def _active(self):
        return self.current is not None and self.current.process.poll() is None

    def running(self):
        with self.lock:
            return self._active()

    def start(self, key: str):
        if key not in BY_KEY:
            raise ValueError('Unknown lab')
        lab = BY_KEY[key]
        with self.lock:
            if self._active():
                if self.current.lab == key:
                    return self.status()
                raise Busy(f'{self.current.lab} owns the simulation session. Stop it before launching {key}.')
            if self.probe(lab.port):
                raise Busy(f'Port {lab.port} is already in use by an unmanaged process. Stop that server or use it standalone; Hub will not terminate it.')
            # Refuse a new session until any tracked exit has been reaped.
            if self.current is not None:
                self.current.process.wait(timeout=1)
                self.current = None
            self.logs.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
            path = self.logs / f'{stamp}_{key}.log'
            # Do not start Gazebo or other lab processes when the Hub starts.
            command = [self.python, str(ROOT / lab.entrypoint), '--no-browser']
            with path.open('ab', buffering=0) as stream:
                try:
                    proc = self.spawn(command, cwd=str(ROOT), stdout=stream,
                                      stderr=subprocess.STDOUT, start_new_session=True,
                                      env=child_environment())
                except OSError as exc:
                    self.last_error = str(exc)
                    raise RuntimeError(f'Could not start {key}: {exc}') from exc
            self.current = Session(key, proc, path, time.time(), stamp)
            self.last_log = path
            self.last_error = ''
            return self.status()

    def stop(self):
        with self.lock:
            session = self.current
            if session is None:
                return self.status()
            proc = session.process
            if proc.poll() is None:
                # SIGINT allows native servers to run their KeyboardInterrupt
                # finally blocks and close their own Gazebo/RViz processes.
                # Escalation is a last resort, restricted to this owned group.
                try:
                    signal_group(proc.pid, signal.SIGINT, missing_ok=False)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    try:
                        signal_group(proc.pid, signal.SIGTERM, missing_ok=False)
                    except ProcessLookupError:
                        pass
                    try:
                        proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        try:
                            signal_group(proc.pid, signal.SIGKILL, missing_ok=False)
                        except ProcessLookupError:
                            pass
                        proc.wait(timeout=3)
            else:
                proc.wait(timeout=1)
            self.current = None
            return self.status()

    def restart(self, key: str):
        with self.lock:
            if self._active() and self.current.lab != key:
                raise Busy(f'Stop {self.current.lab} before restarting {key}')
            self.stop()
            return self.start(key)

    def status(self):
        with self.lock:
            s = self.current
            if s is None:
                return {'state': 'stopped', 'lab': None, 'ready': False,
                        'log': self.last_log.name if self.last_log else None,
                        'error': self.last_error}
            ret = s.process.poll()
            if ret is not None:
                self.last_error = f'{s.lab} exited with status {ret}; inspect logs.'
                state = 'exited'
            else:
                state = 'ready' if self.probe(BY_KEY[s.lab].port) else 'starting'
            return {'state': state, 'lab': s.lab, 'ready': state == 'ready',
                    'port': BY_KEY[s.lab].port, 'started_at': s.started,
                    'log': s.log_path.name, 'exit_code': ret,
                    'error': self.last_error if ret is not None else ''}

    def log(self, limit=16000):
        with self.lock:
            path = self.current.log_path if self.current else self.last_log
        if path is None or not path.is_file():
            return ''
        from tools.labs.shared.log_text import clean
        with path.open('rb') as stream:
            stream.seek(max(0, path.stat().st_size - limit))
            return clean(stream.read().decode('utf-8', errors='replace'))

    def close(self):
        self.stop()
