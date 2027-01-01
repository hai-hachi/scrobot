"""Syntax-check executable inline browser scripts, without starting a server."""
import re
import subprocess
import sys
import tempfile
from pathlib import Path


def check(path):
    html = Path(path).read_text(encoding="utf-8")
    scripts = re.findall(r"<script\b([^>]*)>([\s\S]*?)</script\s*>", html, re.IGNORECASE)
    inline = [(attrs, body) for attrs, body in scripts
              if not re.search(r"\bsrc\s*=", attrs, re.IGNORECASE)]
    assert inline, f"No inline JavaScript blocks found in {path}"
    checked = 0
    with tempfile.TemporaryDirectory() as directory:
        for index, (attrs, body) in enumerate(inline, start=1):
            kind = re.search(r"\btype\s*=\s*[\"']?([^\"'>\s]+)", attrs, re.IGNORECASE)
            if kind and kind.group(1).lower() not in (
                    "text/javascript", "application/javascript", "module"):
                continue
            script = Path(directory) / f"inline-{index}.js"
            script.write_text(body, encoding="utf-8")
            subprocess.run(["node", "--check", str(script)], check=True)
            checked += 1
    assert checked, f"No executable inline JavaScript blocks found in {path}"
    print(f"{path}: {checked} executable inline JavaScript block(s) passed")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit("usage: check_inline_js.py HTML [HTML ...]")
    for path in sys.argv[1:]:
        check(path)
