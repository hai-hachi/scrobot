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
from shared.web_assets import read_web_asset
from shared.lab_ui import log_tail as lab_log_tail
from shared.runtime_status import runtime_status
from shared.sim_speed import get as read_speed, save as save_speed, response as speed_response
HTML = Path(__file__).resolve().parents[1] / 'web/index.html'
CAMERAS = {'robot': '/camera/color', 'overhead': '/lighting_lab/overhead', 'free': '/lighting_lab/free'}

class Handler(BaseHTTPRequestHandler):
    lab: Lab = None

    def reply(self, status, data, content_type="application/json"):
        body = data if isinstance(data, bytes) else json.dumps(data).encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/":
            self.reply(200, read_web_asset(HTML), "text/html; charset=utf-8")
        elif path == "/api/sim-speed":
            self.reply(200, speed_response("lighting", self.lab.proc is not None and self.lab.proc.poll() is None))
        elif path == "/api/status":
            result = self.lab.adapter.status()
            sim = result.get("sim", {})
            feeds = result.get("feeds", {})
            world_age = sim.get("stats_age_s")
            robot_age = feeds.get("robot", {}).get("age_s")
            result["runtime_contract"] = runtime_status(
                self.lab.proc,
                started_at=self.lab.started_at,
                started_monotonic=self.lab.started_monotonic,
                checks={
                    "world_statistics": {
                        "ready": world_age is not None and world_age < 5.0,
                        "message": "Waiting for fresh Gazebo world statistics.",
                    },
                    "robot_rgb_camera": {
                        "ready": robot_age is not None and robot_age < 5.0,
                        "message": "Waiting for the robot RGB camera feed.",
                    },
                    "overhead_camera": {
                        "ready": feeds.get("overhead", {}).get("age_s") is not None
                            and feeds["overhead"]["age_s"] < 5.0,
                        "required": False,
                    },
                    "free_camera": {
                        "ready": feeds.get("free", {}).get("age_s") is not None
                            and feeds["free"]["age_s"] < 5.0,
                        "required": False,
                    },
                },
                log_ref=self.lab.log,
                managed=self.lab.owns_simulation,
                startup_timeout_s=45.0,
            )
            result["gazebo_alive"] = (
                self.lab.proc.poll() is None if self.lab.proc is not None else None
            )
            result["gazebo_gui"] = self.lab.gui.status()
            result["rtf_cap"] = read_speed("lighting")
            result["logs"] = {"gazebo": lab_log_tail(self.lab.log),
                              "gazebo_gui": lab_log_tail(self.lab.gui.log_path)}
            self.reply(200, result)
        elif path.startswith("/frame/"):
            key = path.split("/")[-1]
            if key not in CAMERAS:
                self.reply(404, {"error": "Unknown camera"})
                return
            jpg = self.lab.adapter.get_frame(key)
            if jpg is None:
                self.reply(503, {"error": f"Waiting for {CAMERAS[key]}"})
            else:
                self.reply(200, jpg, "image/jpeg")
        else:
            self.reply(404, {"error": "Not found"})

    def do_POST(self):
        path = urlparse(self.path).path
        if path not in ("/api/lights", "/api/materials", "/api/robot",
                        "/api/free", "/api/shuttles", "/api/preset",
                        "/api/venue", "/api/orbit", "/api/config",
                        "/api/publish", "/api/preview",
                        "/api/light_frames", "/api/render_budget",
                        "/api/gazebo-gui/open", "/api/gazebo-gui/close",
                        "/api/sim-speed"):
            self.reply(404, {"error": "Unknown action"})
            return
        size = int(self.headers.get("Content-Length", "0"))
        if size < 1 or size > 16384:
            self.reply(400, {"error": "Invalid request size"})
            return
        try:
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload, dict):
                raise ValueError("Expected a JSON object")
            generation = None
            if path in self.lab.command_generations:
                with self.lab.command_generation_lock:
                    self.lab.command_generations[path] += 1
                    generation = self.lab.command_generations[path]
            with self.lab.lock:
                if generation is not None:
                    with self.lab.command_generation_lock:
                        stale = self.lab.command_generations[path] != generation
                    if stale:
                        self.reply(200, {"ok": True, "superseded": True,
                                         "message": "Replaced by a newer request"})
                        return
                if path == "/api/sim-speed":
                    if set(payload) != {"max_rtf"}:
                        raise ValueError("Set only max_rtf")
                    speed = save_speed("lighting", payload["max_rtf"])
                    text = f"Saved {speed:.2f}x RTF cap. Restart Gazebo to apply."
                elif path == "/api/gazebo-gui/open":
                    if payload:
                        raise ValueError("Gazebo GUI open expects empty object")
                    if self.lab.owns_simulation and (
                        self.lab.proc is None or self.lab.proc.poll() is not None
                    ):
                        raise RuntimeError("Start Gazebo before opening its GUI")
                    text = self.lab.gui.open()
                elif path == "/api/gazebo-gui/close":
                    if payload:
                        raise ValueError("Gazebo GUI close expects empty object")
                    text = self.lab.gui.close()
                elif path == "/api/lights":
                    text = self.lab.adapter.apply_lights(payload)
                elif path == "/api/materials":
                    text = self.lab.adapter.apply_materials(payload)
                elif path in ("/api/robot", "/api/free"):
                    text = self.lab.adapter.move_camera(payload, path[5:])
                elif path == "/api/shuttles":
                    text = self.lab.spawn_shuttles(payload)
                elif path == "/api/venue":
                    text = self.lab.apply_venue(payload)
                elif path == "/api/orbit":
                    text = self.lab.adapter.sync_gui_camera(
                        payload.get("follow", False),
                        payload.get("copy_now", False)
                    )
                elif path == "/api/preview":
                    text = self.lab.adapter.configure_preview(payload)
                elif path == "/api/light_frames":
                    text = self.lab.adapter.configure_frames(payload)
                elif path == "/api/render_budget":
                    text = self.lab.apply_render_budget(payload)
                elif path == "/api/config":
                    text = self.lab.save_config(payload)
                elif path == "/api/publish":
                    if payload:
                        raise ValueError("Publishing uses the saved lab YAML, not payload fields")
                    text = self.lab.publish_main_simulation()
                else:
                    text = self.lab.save_preset(payload)
            self.reply(200, {"ok": True, "message": text})
        except (KeyError, ValueError, TypeError, RuntimeError,
                subprocess.TimeoutExpired) as exc:
            self.lab.adapter.errors.append(str(exc))
            self.reply(400, {"ok": False, "error": str(exc)})
        except Exception as exc:
            self.lab.adapter.errors.append(f"Internal error: {exc}")
            self.reply(500, {"ok": False, "error": "Internal error; see Python console"})

    def log_message(self, fmt, *args):
        # Avoid an access-log line for every camera JPEG frame.
        if not self.path.startswith(("/frame/", "/api/status")):
            super().log_message(fmt, *args)

