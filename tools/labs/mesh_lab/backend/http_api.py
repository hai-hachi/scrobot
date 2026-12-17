"""HTTP transport for Mesh Lab; runtime ownership remains in server.py."""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler
import json
from pathlib import Path
import subprocess
from urllib.parse import urlparse

from tools.labs.shared.web_assets import read_web_asset
from tools.labs.shared.sim_speed import save as save_speed, response as speed_response
from tools.labs.mesh_lab.audit import audit
from tools.labs.mesh_lab.settings import save_settings

HTML_FILE = Path(__file__).resolve().parents[1] / "index.html"


class Handler(BaseHTTPRequestHandler):
    lab = None

    def send_json(self, status, data):
        output = json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(output)))
        self.end_headers()
        self.wfile.write(output)

    def do_GET(self):
        path = urlparse(self.path).path
        try:
            if path == "/":
                data = read_web_asset(HTML_FILE)
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif path == "/api/sim-speed":
                self.send_json(200,speed_response("mesh", bool(self.lab.proc and self.lab.proc.poll() is None)))
            elif path == "/api/status":
                self.send_json(200, self.lab.status())
            elif path == "/api/audit":
                self.send_json(200, audit(self.lab.settings["robot_visual_mode"]))
            else:
                self.send_json(404, {"error": "Unknown endpoint"})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            self.send_json(500, {"error": str(exc)})

    def do_POST(self):
        path = urlparse(self.path).path
        if path not in ("/api/apply", "/api/save", "/api/rviz/open",
                        "/api/rviz/close", "/api/benchmark",
                        "/api/gazebo-gui/open", "/api/gazebo-gui/close",
                        "/api/sim-speed"):
            self.send_json(404, {"error": "Unknown endpoint"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if size < 0 or size > 8192:
                raise ValueError("Invalid request size")
            payload = json.loads(self.rfile.read(size)) if size else {}
            if not isinstance(payload, dict):
                raise ValueError("Expected an object")
            with self.lab.lock:
                if path == "/api/sim-speed":
                    if set(payload) != {"max_rtf"}:raise ValueError("Set only max_rtf")
                    speed=save_speed("mesh",payload["max_rtf"])
                    msg=f"Saved {speed:.2f}x RTF cap; restart Gazebo to apply"
                elif path == "/api/apply":
                    self.lab.restart(payload)
                    msg = "Restarted temporary inspection world; saved YAML unchanged"
                elif path == "/api/save":
                    p = save_settings(payload)
                    msg = f"Saved Mesh Lab preferences to {p}; production unchanged"
                elif path == "/api/gazebo-gui/open":
                    if payload:
                        raise ValueError("GUI open expects empty object")
                    if not self.lab.proc or self.lab.proc.poll() is not None:
                        raise RuntimeError("Start Gazebo before opening the GUI")
                    msg = self.lab.gui.open()
                elif path == "/api/gazebo-gui/close":
                    if payload:
                        raise ValueError("GUI close expects empty object")
                    msg = self.lab.gui.close()
                elif path == "/api/rviz/open":
                    msg = self.lab.open_rviz()
                elif path == "/api/rviz/close":
                    msg = self.lab.close_rviz()
                else:
                    msg = self.lab.begin_benchmark()
            self.send_json(200, {"ok": True, "message": msg})
        except (ValueError, OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            self.send_json(400, {"ok": False, "error": str(exc)})

    def log_message(self, fmt, *args):
        if not self.path.startswith(("/api/status", "/api/audit")):
            super().log_message(fmt, *args)

