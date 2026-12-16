#!/usr/bin/env python3
"""Compatibility launcher for the unified Planner, Tracker and Integration server."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from planning.web_server import main  # noqa: E402

if __name__ == "__main__":
    main()
