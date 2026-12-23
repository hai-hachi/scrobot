#!/usr/bin/env python3
"""Synchronize shared Nav2-style components into self-contained lab pages.

Usage:
    python3 tools/labs/shared/sync_lab_theme.py --check
    python3 tools/labs/shared/sync_lab_theme.py --write
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[3]
THEME = ROOT / "tools/labs/shared/lab_theme.css"
LAYOUT = ROOT / "tools/labs/shared/lab_layout.js"
COMPONENTS = ROOT / "tools/labs/shared/lab_components.js"
COMPONENT_CSS = ROOT / "tools/labs/shared/lab_components.css"
PERFORMANCE_HTML = ROOT / "tools/labs/performance_lab/web/index.html"
LAYOUT_START = "<!-- SCROBOT_LAB_LAYOUT_BEGIN -->"
LAYOUT_END = "<!-- SCROBOT_LAB_LAYOUT_END -->"
COMPONENT_START = "<!-- SCROBOT_LAB_COMPONENTS_BEGIN -->"
COMPONENT_END = "<!-- SCROBOT_LAB_COMPONENTS_END -->"
INLINE = tuple(ROOT / ("tools/labs/" + name + "/web/" + ("dashboard.html" if name == "odometry_lab" else "index.html")) for name in (
    "lighting_lab", "camera_lab", "mobility_lab", "odometry_lab",
    "yolo_lab", "mesh_lab",
))
EXTERNAL = ROOT / "tools/labs/performance_lab/web/style.css"
START = "/* SCROBOT_LAB_THEME_BEGIN */"
END = "/* SCROBOT_LAB_THEME_END */"


def shared_css():
    return THEME.read_text(encoding="utf-8").rstrip() + "\n" + COMPONENT_CSS.read_text(encoding="utf-8").rstrip()


def block():
    return START + "\n" + shared_css() + "\n" + END


def render_external(source):
    """Synchronize Performance Lab shared CSS without visible marker comments.

    The generated shared CSS remains the final block in this external file.
    Its exact contents let later syncs replace it without marker comments.
    """
    replacement = shared_css()
    old = re.compile(re.escape(START) + r"[\s\S]*?" + re.escape(END))
    if START in source or END in source:
        if source.count(START) != 1 or source.count(END) != 1:
            raise ValueError("Expected one complete theme marker pair")
        source = old.sub("", source, count=1).rstrip()
    else:
        current = source.rstrip()
        if current.endswith(replacement):
            source = current[:-len(replacement)].rstrip()
        elif replacement in current:
            raise ValueError("Expected generated shared CSS at the end of performance style.css")
        else:
            source = current
    return source.rstrip() + "\n\n" + replacement + "\n"




def render_performance_html(source):
    """Drop the legacy raw CSS block accidentally appended after </html>.

    Performance Lab uses /style.css. A shared theme block after the HTML
    document is not CSS to the browser; it becomes visible page text.
    Preserve the actual document and remove only the complete legacy tail.
    """
    html_end = source.rfind("</html>")
    if html_end < 0:
        raise ValueError("Performance Lab HTML is missing its closing </html> tag")
    document_end = html_end + len("</html>")
    trailing = source[document_end:]
    if not trailing.strip():
        return source
    if START not in trailing and END not in trailing:
        raise ValueError("Unexpected non-whitespace content after Performance Lab </html>")
    if trailing.count(START) != 1 or trailing.count(END) != 1:
        raise ValueError("Expected one complete legacy theme block after Performance Lab </html>")
    if trailing.index(START) > trailing.index(END):
        raise ValueError("Legacy Performance Lab theme markers are out of order")
    return source[:document_end].rstrip() + "\\n"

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



def layout_block(lab):
    source = LAYOUT.read_text(encoding="utf-8").rstrip()
    if "</script" in source.lower():
        raise ValueError("Shared layout source contains a closing script tag")
    return (LAYOUT_START + "\n" +
            '<script id="scrobot-layout" data-lab="' + lab + '">\n' +
            source + "\n</script>\n" + LAYOUT_END)


def render_layout(source, lab):
    replacement = layout_block(lab)
    pattern = re.compile(re.escape(LAYOUT_START) + r"[\s\S]*?" + re.escape(LAYOUT_END))
    if LAYOUT_START in source or LAYOUT_END in source:
        if source.count(LAYOUT_START) != 1 or source.count(LAYOUT_END) != 1:
            raise ValueError("Expected one complete layout marker pair")
        return pattern.sub(lambda _: replacement, source, count=1)
    if source.count("</body>") != 1:
        raise ValueError("Expected one closing body tag")
    return source.replace("</body>", replacement + "\n</body>")


def render_components(source):
    js = COMPONENTS.read_text(encoding="utf-8").rstrip()
    if "</script" in js.lower():
        raise ValueError("Component script cannot contain a closing script tag")
    replacement = COMPONENT_START + "\n<script id=\"scrobot-components\">\n" + js + "\n</script>\n" + COMPONENT_END
    pattern = re.compile(re.escape(COMPONENT_START) + r"[\s\S]*?" + re.escape(COMPONENT_END))
    if COMPONENT_START in source or COMPONENT_END in source:
        if source.count(COMPONENT_START) != 1 or source.count(COMPONENT_END) != 1:
            raise ValueError("Expected one complete component marker pair")
        return pattern.sub(lambda _: replacement, source, count=1)
    if source.count("</body>") != 1:
        raise ValueError("Expected one closing body tag")
    return source.replace("</body>", replacement + "\n</body>")


def expected_for(path, original):
    path = path.resolve()
    inline_path = next((candidate for candidate in INLINE if candidate.resolve() == path), None)
    is_performance = path == PERFORMANCE_HTML.resolve()
    if path == EXTERNAL.resolve():
        expected = render_external(original)
    elif is_performance:
        expected = render_performance_html(original)
    else:
        expected = render(original, inline=inline_path is not None)
    if inline_path is not None or is_performance:
        lab = (PERFORMANCE_HTML if is_performance else inline_path).parents[1].name.removesuffix("_lab")
        expected = render_components(render_layout(expected, lab))
    return expected


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--write", action="store_true")
    args = parser.parse_args()
    mismatches = []
    for path in (*INLINE, EXTERNAL, PERFORMANCE_HTML):
        original = path.read_text(encoding="utf-8")
        expected = expected_for(path, original)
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
        print("All seven standalone lab styles and layouts are synchronized.")


if __name__ == "__main__":
    main()
