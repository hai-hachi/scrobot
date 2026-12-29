"""Lifecycle primitives for subprocesses launched in their own session.

Callers must own the process group (start_new_session=True). Never pass
an attached or externally managed process. Timeout policy belongs to callers.
"""
import os
import signal
import subprocess
import time


def is_running(proc):
    return proc is not None and proc.poll() is None


def _group_exists(pgid):
    """Return whether an owned process group still has kernel members."""
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        # The group exists, but the caller cannot signal it.
        return True
    return True


def _wait_for_group_exit(proc, pgid, timeout):
    """Wait for every member of an owned process group, reaping its leader."""
    deadline = time.monotonic() + max(0.0, float(timeout))
    while True:
        # poll() reaps a tracked Popen leader. Stale groups have no handle.
        if proc is not None:
            proc.poll()
        if not _group_exists(pgid):
            return True
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False
        time.sleep(min(0.05, remaining))


def _reap_leader(proc):
    try:
        proc.wait(timeout=0)
    except subprocess.TimeoutExpired:
        # A process group should not disappear while its session leader is
        # still running, but preserve best-effort shutdown if it does.
        pass


def stop_process_group(pgid, *, timeouts=(15, 5, 5)):
    """Stop a process group by ID when its original Popen handle is unavailable.

    This is intended for narrowly identified stale groups whose original
    backend process has exited. Callers must verify ownership before signalling.
    """
    if not isinstance(pgid, int) or pgid <= 0:
        return False
    if not _group_exists(pgid):
        return True

    for sig, timeout in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL),
                            timeouts, strict=True):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return True
        if _wait_for_group_exit(None, pgid, timeout):
            return True
    return not _group_exists(pgid)


def stop_process(proc, *, timeouts=(15, 5, 5)):
    """Stop an owned group and return True only after the group has vanished.

    The Popen leader may exit before a child in its process group. Therefore
    leader.poll() is not a sufficient early-exit check: continue signalling
    the recorded group ID until the whole group is gone or escalation expires.
    """
    if proc is None:
        return True
    pgid = getattr(proc, "pid", None)
    if not isinstance(pgid, int) or pgid <= 0:
        return not is_running(proc)
    if not _group_exists(pgid):
        _reap_leader(proc)
        return True

    for sig, timeout in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL),
                            timeouts, strict=True):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            _reap_leader(proc)
            return True
        if _wait_for_group_exit(proc, pgid, timeout):
            _reap_leader(proc)
            return True

    _reap_leader(proc)
    return not _group_exists(pgid)


def install_sigterm_handler():
    """Route SIGTERM through the server's existing KeyboardInterrupt cleanup.

    Lab entrypoints already release managed processes in a finally block after
    KeyboardInterrupt. Raising it here gives systemd's normal SIGTERM stop the
    same deterministic cleanup path as Ctrl+C.
    """
    def handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt("SIGTERM received; shutting down lab runtime")

    signal.signal(signal.SIGTERM, handle_sigterm)


def signal_group(pid, sig, *, missing_ok=True):
    """Signal an owned process group; an already absent group is harmless."""
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        if not missing_ok:
            raise


def interrupt_process(proc, sig=signal.SIGINT):
    """Nonblocking signal for a running owned process group."""
    if is_running(proc):
        signal_group(proc.pid, sig)
