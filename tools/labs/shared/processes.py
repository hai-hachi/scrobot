"""Lifecycle primitives for subprocesses launched in their own session.

Callers must own the process group (start_new_session=True). Never pass
an attached or externally managed process. Timeout policy belongs to callers.
"""
import os
import signal
import subprocess


def is_running(proc):
    return proc is not None and proc.poll() is None


def stop_process(proc, *, timeouts=(15, 5, 5)):
    """Stop an owned group, preserving SIGINT/TERM/KILL escalation.

    Return whether the leader has exited; do not claim all descendants
    have exited. Preserve the caller's existing best-effort semantics.
    """
    if not is_running(proc):
        return True
    for sig, timeout in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL),
                            timeouts, strict=True):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=timeout)
            return True
        except (ProcessLookupError, subprocess.TimeoutExpired):
            continue
    return not is_running(proc)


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
