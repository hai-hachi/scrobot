"""Local-only Mission Lab HTTP API and Nav2-compatible asset serving."""
from __future__ import annotations
from http.server import BaseHTTPRequestHandler
import json
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from tools.labs.shared.browser_assets import browser_asset
from tools.labs.shared.sim_speed import get as get_speed, save as save_speed
from tools.labs.mission_lab.backend.config import load, save
from tools.labs.mission_lab.backend.production_config import snapshot as production_snapshot

ROOT = Path(__file__).resolve().parents[3]
WEB = Path(__file__).resolve().parent / "web"
NAV2_STYLE = ROOT / "tools/labs/nav2_lab/planning/web/style.css"
NAV2_RTF_CONTROL = ROOT / "tools/labs/nav2_lab/shared/rtf_control.js"
MAX_BODY = 32768


class Handler(BaseHTTPRequestHandler):
    runtime = None

    def log_message(self, *args):
        return

    def _send(self, body, code=200, mime="application/json; charset=utf-8"):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        for key, value in (
            ("Content-Type", mime), ("Content-Length", str(len(data))),
            ("Cache-Control", "no-store"), ("X-Content-Type-Options", "nosniff"),
            ("Referrer-Policy", "same-origin"), ("X-Frame-Options", "SAMEORIGIN"),
        ):
            self.send_header(key, value)
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def reply(self, value, code=200):
        return self._send(json.dumps(value, allow_nan=False).encode("utf-8"), code)

    def _local(self):
        return self.headers.get("Host", "") in (
            f"127.0.0.1:{self.server.server_port}",
            f"localhost:{self.server.server_port}",
        )

    def do_GET(self):
        if not self._local():
            return self.reply({"error": "Local host header required"}, 403)
        path = urlsplit(self.path).path
        try:
            if path == "/api/status":
                status = self.runtime.status()
                return self.reply({
                    "runtime": status,
                    "runtime_contract": status["runtime_contract"],
                    "log": self.runtime.log(),
                })
            if path == "/api/config":
                return self.reply({"settings": load()})
            if path == "/api/production-config":
                return self.reply({"configuration": production_snapshot()})
            if path == "/api/batch/status":
                return self.reply({"batch": self.runtime.batch_status()})
            if path == "/api/batch/results":
                query = parse_qs(urlsplit(self.path).query)
                batch_id = query.get("batch_id", [None])[0]
                return self.reply(self.runtime.batch_results(batch_id))
            if path in ("/api/speed", "/api/sim-speed"):
                return self.reply({"max_rtf": get_speed("mission"),
                                   "running": self.runtime.status()["state"] == "running"})
            if path == "/api/log":
                return self.reply({"text": self.runtime.log()})
            if path in ("/", "/index.html"):
                path = "/index.html"
            if path == "/style.css":
                return self._send(NAV2_STYLE.read_bytes(), mime="text/css; charset=utf-8")
            if path == "/mission-style.css":
                return self._send((WEB / "style.css").read_bytes(), mime="text/css; charset=utf-8")
            if path == "/lab-rtf.js":
                return self._send(NAV2_RTF_CONTROL.read_bytes(),
                                  mime="text/javascript; charset=utf-8")
            asset = browser_asset(path, nav2=True)
            if asset:
                source, mime = asset
                return self._send(source.read_bytes(), mime=mime)
            assets = {"/index.html": ("text/html; charset=utf-8", "index.html"),
                      "/app.js": ("text/javascript; charset=utf-8", "app.js")}
            if path in assets:
                mime, filename = assets[path]
                return self._send((WEB / filename).read_bytes(), mime=mime)
            return self.reply({"error": "Not found"}, 404)
        except (ValueError, OSError) as exc:
            return self.reply({"error": str(exc)}, 400)
        except Exception as exc:
            return self.reply({"error": "Mission Lab error: " + type(exc).__name__}, 500)

    def do_POST(self):
        if not self._local():
            return self.reply({"error": "Local host header required"}, 403)
        host, origin = self.headers.get("Host", ""), self.headers.get("Origin")
        if origin and origin != "http://" + host:
            return self.reply({"error": "Cross-origin request rejected"}, 403)
        path = urlsplit(self.path).path
        if path == "/api/sim-speed":
            if origin != "http://" + host:
                return self.reply({"error": "Same-origin RTF request required"}, 403)
        elif self.headers.get("X-SCROBOT-LAB") != "mission":
            return self.reply({"error": "Mission Lab JSON request header required"}, 403)
        if self.headers.get("Content-Type", "").split(";")[0].strip().lower() != "application/json":
            return self.reply({"error": "Mission Lab JSON request header required"}, 403)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_BODY:
                return self.reply({"error": "Invalid request length"}, 413)
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                return self.reply({"error": "Expected a JSON object"}, 400)
            path = urlsplit(self.path).path
            if path == "/api/config/save":
                return self.reply({"saved": True, "path": str(save(data.get("settings")))})
            if path == "/api/runtime/start":
                return self.reply({"runtime": self.runtime.start(load())})
            if path == "/api/runtime/stop":
                return self.reply({"runtime": self.runtime.stop()})
            if path == "/api/gazebo-gui/open":
                return self.reply({"runtime": self.runtime.open_gui()})
            if path == "/api/gazebo-gui/close":
                return self.reply({"runtime": self.runtime.close_gui()})
            if path == "/api/rviz/open":
                return self.reply({"runtime": self.runtime.open_rviz()})
            if path == "/api/rviz/close":
                return self.reply({"runtime": self.runtime.close_rviz()})
            if path == "/api/batch/start":
                settings = data.get("settings")
                save(settings)
                pose_names = data.get("pose_names")
                return self.reply({"batch": self.runtime.start_batch(load(), pose_names)}, 202)
            if path == "/api/batch/abort":
                return self.reply({"batch": self.runtime.abort_batch()})
            if path == "/api/batch/delete":
                return self.reply(self.runtime.delete_batch(data.get("batch_id")))
            if path in ("/api/speed/save", "/api/sim-speed"):
                if path == "/api/sim-speed":
                    if set(data) != {"max_rtf"}:
                        raise ValueError("Set only max_rtf")
                    value = save_speed("mission", data["max_rtf"])
                else:
                    value = save_speed("mission", data.get("value"))
                return self.reply({"max_rtf": value,
                    "restart_required": self.runtime.status()["state"] == "running"})
            return self.reply({"error": "Not found"}, 404)
        except (ValueError, RuntimeError, OSError) as exc:
            return self.reply({"error": str(exc)}, 400)
        except (json.JSONDecodeError, TypeError) as exc:
            return self.reply({"error": "Invalid JSON request"}, 400)
        except Exception as exc:
            return self.reply({"error": "Mission Lab error: " + type(exc).__name__}, 500)
