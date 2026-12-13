#!/usr/bin/env python3
"""Keep the standalone lab CSS overrides synchronized with one source file.

Usage:
    python3 tools/shared/sync_lab_theme.py --check
    python3 tools/shared/sync_lab_theme.py --write
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
THEME = ROOT / "tools/shared/lab_theme.css"
INLINE = tuple(ROOT / ("tools/" + name + "/index.html") for name in (
    "lighting_lab", "camera_lab", "mobility_lab", "odometry_lab",
    "yolo_lab", "mesh_lab",
))
EXTERNAL = ROOT / "tools/performance_lab/web/style.css"
START = "/* SCROBOT_LAB_THEME_BEGIN */"
END = "/* SCROBOT_LAB_THEME_END */"


def block():
    return START + "\n" + THEME.read_text(encoding="utf-8").rstrip() + "\n" + END


def render(source, *, inline):
    replacement = block()
    old = re.compile(re.escape(START) + r"[\s\S]*?" + re.escape(END))
    if START in source or END in source:
        if source.count(START) != 1 or source.count(END) != 1:
            raise ValueError("Expected one complete theme marker pair")
        return old.sub(lambda _: replacement, source, count=1)
    if inline:
        if source.count("</style>") != 1:
            raise ValueError("Expected a single inline CSS section")
        return source.replace("</style>", replacement + "\n</style>")
    return source.rstrip() + "\n\n" + replacement + "\n"


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--write", action="store_true")
    args = parser.parse_args()
    mismatches = []
    for path in (*INLINE, EXTERNAL):
        original = path.read_text(encoding="utf-8")
        expected = render(original, inline=path in INLINE)
        if original != expected:
            mismatches.append(path.relative_to(ROOT))
            if args.write:
                path.write_text(expected, encoding="utf-8")
    if mismatches:
        for name in mismatches:
            print(("Updated " if args.write else "Unsynchronized ") + str(name))
    if args.check and mismatches:
        raise SystemExit(1)
    if not mismatches:
        print("All seven non-Nav2 lab styles are synchronized.")


if __name__ == "__main__":
    main()
