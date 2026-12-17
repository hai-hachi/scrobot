"""Lab HTTP transport; preserve existing endpoint contracts."""
from __future__ import annotations
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlparse, urlsplit, parse_qs, unquote
import json
import os
import subprocess
import time
import threading
import re
from modes import COLOR, DEPTH, DEFAULT, validate
from tag_math import TAG_DEFAULT, VENUE, validate as validate_tag
from shared.lab_configs import read as read_lab_yaml, path_for as lab_yaml_path
from shared.sim_speed import save as save_speed, response as speed_response
from shared.web_assets import read_web_asset
HERE = Path(__file__).resolve().parents[1]
RESULTS = HERE.parents[2] / 'evaluation_results/camera_lab'

class Handler(BaseHTTPRequestHandler):
    def respond(self, status, payload):
        body = json.dumps(payload).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        route = urlparse(self.path).path
        if route == "/":
            payload = read_web_asset(HERE / "index.html")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
        elif route == "/api/sim-speed":
            lab = self.server.lab
            self.respond(200, speed_response("camera", bool(lab.procs.get("gazebo") and lab.procs["gazebo"].poll() is None)))
        elif route == "/api/status":
            self.respond(200, self.server.lab.status())
        elif route == "/api/modes":
            self.respond(200, {"color": COLOR, "depth": DEPTH,
                               "default": validate(read_lab_yaml("camera") or dict(DEFAULT)),
                               "tag_default": validate_tag(read_lab_yaml("apriltags") or dict(TAG_DEFAULT)),
                               "lighting_yaml": str(lab_yaml_path("lighting")),
                               "venue": VENUE})
        elif route == "/api/tag/image":
            file = RESULTS / "tag_preview.jpg"
            if not file.is_file() or time.time()-file.stat().st_mtime>4:
                return self.respond(503, {"error": "No fresh AprilTag RGB overlay"})
            payload = file.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError,ConnectionResetError):
                pass
        elif route == "/api/tag/sweep/result":
            with self.server.lab.lock:
                file = self.server.lab.sweep.get("file")
                if not file or not Path(file).is_file():
                    return self.respond(404, {"error": "No completed sweep"})
                self.respond(200, json.loads(Path(file).read_text()))
        else:
            self.respond(404, {"error": "Unknown endpoint"})

    def do_POST(self):
        route = urlparse(self.path).path
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 1 <= size <= 4096:
                raise ValueError("Invalid request size")
            data = json.loads(self.rfile.read(size))
            lab = self.server.lab
            if route == "/api/sim-speed":
                if set(data) != {"max_rtf"}:raise ValueError("Set only max_rtf")
                result={"max_rtf":save_speed("camera",data["max_rtf"]),
                        "restart_required":True}
            elif route == "/api/start":
                result = lab.start(data)
            elif route == "/api/tag/start":
                result = lab.start_tags(data)
            elif route == "/api/tag/pose":
                result = lab.place_robot(data)
            elif route == "/api/tag/noise":
                result = lab.set_noise(data)
            elif route == "/api/tag/geometry":
                result = lab.update_all_tag_geometry(data)
            elif route == "/api/tag/sweep":
                result = lab.begin_sweep(data)
            elif route == "/api/tag/cancel":
                result = lab.cancel_sweep()
            elif route == "/api/config/camera/save":
                result = lab.save_lab_camera_yaml(data)
            elif route == "/api/config/apriltags/save":
                result = lab.save_lab_apriltags_yaml(data)
            elif route == "/api/tag/publish":
                if data != {"confirm": True}:
                    raise ValueError("Explicit confirmation is required to update production tags")
                result = lab.publish_tag_configuration()
            elif route == "/api/stop":
                result = lab.stop()
            elif route == "/api/gazebo-gui/open":
                if data != {}:
                    raise ValueError("Gazebo GUI open requires an empty request")
                result = lab.open_gazebo_gui()
            elif route == "/api/gazebo-gui/close":
                if data != {}:
                    raise ValueError("Gazebo GUI close requires an empty request")
                result = lab.close_gazebo_gui()
            elif route == "/api/save":
                result = lab.save()
            elif route == "/api/publish":
                if data != {"confirm": True}:
                    raise ValueError("Confirm publishing camera YAML first")
                result = lab.publish()
            else:
                return self.respond(404, {"error": "Unknown action"})
            self.respond(200, result)
        except (OSError, ValueError, TypeError, KeyError, RuntimeError,
                subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
            self.respond(400, {"error": str(exc)})

    def log_message(self, *args):
        pass

