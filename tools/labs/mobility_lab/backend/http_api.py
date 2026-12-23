"""Mobility HTTP transport."""
from __future__ import annotations
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlsplit
import json
from shared.web_assets import read_web_asset
from shared.http_responses import send_body, send_json
from shared.sim_speed import save as save_speed, response as speed_response
HERE = Path(__file__).resolve().parents[1]

class Handler(BaseHTTPRequestHandler):
    server_version = "ScrobotMobilityLab/1.0"

    @property
    def lab(self):
        return self.server.lab

    def respond(self, code, payload, content_type="application/json"):
        if isinstance(payload, bytes):
            return send_body(self, payload, status=code, content_type=content_type)
        if isinstance(payload, str):
            return send_body(self, payload.encode("utf-8"), status=code, content_type=content_type)
        return send_json(self, payload, status=code, allow_nan=False, ensure_ascii=False)

    def request_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length < 1 or length > 4_100_000:
            raise ValueError("Invalid request size")
        return json.loads(self.rfile.read(length).decode("utf8"))

    def do_GET(self):
        route = urlsplit(self.path).path
        try:
            if route == "/":
                return self.respond(200, read_web_asset(HERE / "index.html"), "text/html; charset=utf-8")
            if route == "/api/sim-speed":
                return self.respond(200, speed_response("mobility", self.lab.proc is not None and self.lab.proc.poll() is None))
            if route == "/api/status":
                return self.respond(200, self.lab.status())
            if route == "/api/result":
                result = self.lab.bridge.node.result() if self.lab.bridge is not None else None
                return self.respond(200, result or {})
            if route == "/api/last.csv":
                result = self.lab.bridge.node.result() if self.lab.bridge is not None else None
                if not result:
                    raise RuntimeError("No completed experiment")
                return self.respond(200, self.lab.csv_result(result["samples"]), "text/csv; charset=utf-8")
            return self.respond(404, {"error": "Unknown endpoint"})
        except (RuntimeError, ValueError, OSError) as exc:
            return self.respond(400, {"error": str(exc)})

    def do_POST(self):
        route = urlsplit(self.path).path
        try:
            body = self.request_json()
            if route == "/api/sim-speed":
                if set(body) != {"max_rtf"}:
                    raise ValueError("Set only max_rtf")
                result = speed_response("mobility", self.lab.proc is not None and self.lab.proc.poll() is None)
                result["max_rtf"] = save_speed("mobility", body["max_rtf"])
            elif route == "/api/settings":
                if not isinstance(body, dict):
                    raise ValueError("Settings body must be a JSON object")
                result = self.lab.change_settings(body)
            elif route == "/api/run":
                result = self.lab.run()
            elif route == "/api/abort":
                if self.lab.bridge is not None:
                    self.lab.bridge.node.abort()
                result = {"stage": "aborted" if self.lab.bridge is not None else "idle"}
            elif route == "/api/gazebo-gui/open":
                if body != {}:
                    raise ValueError("GUI open expects empty object")
                if not self.lab.status()["gazebo_alive"]:
                    raise RuntimeError("Start Gazebo before opening its GUI")
                result = {"message": self.lab.gui.open()}
            elif route == "/api/gazebo-gui/close":
                if body != {}:
                    raise ValueError("GUI close expects empty object")
                result = {"message": self.lab.gui.close()}
            elif route in ("/api/simulation/start", "/api/simulation/restart"):
                result = self.lab.start_simulation() if route.endswith("/start") else self.lab.restart() or {"started": True}
            elif route == "/api/simulation/stop":
                self.lab.stop_sim()
                result = {"stopped": True}
            elif route == "/api/restart":
                self.lab.restart()
                result = {"started": True}
            elif route == "/api/reference":
                result = self.lab.upload_reference(body.get("csv", ""))
            elif route == "/api/reference/reset":
                result = self.lab.reset_reference()
            elif route == "/api/config/load":
                if body != {}:
                    raise ValueError("Load Lab YAML expects an empty object")
                result = self.lab.load_lab_yaml()
            elif route == "/api/config/save":
                if body != {}:
                    raise ValueError("Save Lab YAML uses current validated settings")
                result = self.lab.save_lab_yaml()
            elif route == "/api/publish":
                if body.get("confirm") is not True:
                    raise ValueError("Publishing requires explicit confirmation")
                result = self.lab.publish()
            elif route == "/api/save":
                result = self.lab.save_result()
            else:
                return self.respond(404, {"error": "Unknown endpoint"})
            return self.respond(200, result)
        except (RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
            return self.respond(400, {"error": str(exc)})

    def log_message(self, fmt, *args):
        if args and not str(args[1] if len(args) > 1 else "").startswith("200"):
            super().log_message(fmt, *args)

