"""Compatibility import; canonical implementation lives in tools/labs/shared."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from shared import process_metrics as _implementation

# Preserve module identity for callers and tests that patch sampler internals.
sys.modules[__name__] = _implementation
