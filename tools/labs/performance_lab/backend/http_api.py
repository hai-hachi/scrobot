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
from tools.labs.shared.web_assets import read_web_asset
WEB = Path(__file__).resolve().parents[1] / 'web'

class Handler(BaseHTTPRequestHandler):
    lab=None
    def reply(self,payload,status=200):
        blob=json.dumps(payload).encode()
        self.send_response(status)
        self.send_header("Content-Type","application/json; charset=utf-8")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Length",str(len(blob)))
        self.end_headers()
        self.wfile.write(blob)

    def do_GET(self):
        path=urlparse(self.path).path
        try:
            if path=="/api/status":return self.reply(self.lab.status())
            if path=="/api/settings":return self.reply(self.lab.settings)
            if path=="/api/history":return self.reply(self.lab.history())
            if path.startswith("/api/history/"):
                name=unquote(path.rsplit("/",1)[-1])
                return self.reply(self.lab.history_one(name))
            file={"/":WEB/"index.html","/app.js":WEB/"app.js",
                  "/style.css":WEB/"style.css"}.get(path)
            if file is None:return self.reply({"error":"Not found"},404)
            blob=read_web_asset(file)
            ext=file.suffix
            mime={".html":"text/html",".js":"application/javascript",
                  ".css":"text/css"}[ext]
            self.send_response(200)
            self.send_header("Content-Type",mime+"; charset=utf-8")
            self.send_header("Cache-Control","no-store")
            self.send_header("Content-Length",str(len(blob)))
            self.end_headers()
            self.wfile.write(blob)
        except (ValueError,RuntimeError) as exc:self.reply({"error":str(exc)},400)
        except Exception as exc:self.reply({"error":str(exc)},500)

    def do_POST(self):
        route=urlparse(self.path).path
        actions={
            "/api/settings":lambda body:self.lab.update_settings(body),
            "/api/save":self.lab.save,
            "/api/start":lambda body:self.lab.start(),
            "/api/stop":lambda body:self.lab.stop(),
            "/api/gazebo/open":lambda body:self.lab.gui_open(),
            "/api/gazebo/close":lambda body:self.lab.gui_close(),
            "/api/rviz/open":lambda body:self.lab.rviz_open(),
            "/api/rviz/close":lambda body:self.lab.rviz_close(),
            "/api/benchmark/start":lambda body:self.lab.benchmark_start(),
            "/api/benchmark/cancel":lambda body:self.lab.benchmark_cancel(),
            "/api/observer/restart":lambda body:self.lab.observer_restart(),
            "/api/history/delete":self.lab.history_delete,
            "/api/audit/start":lambda body:self.lab.audit_start(),
        }
        if route not in actions:return self.reply({"error":"Not found"},404)
        origin=self.headers.get("Origin","")
        if origin and urlparse(origin).hostname not in ("localhost","127.0.0.1"):
            return self.reply({"error":"Cross-origin blocked"},403)
        if self.headers.get("Content-Type","").split(";")[0].strip()!="application/json":
            return self.reply({"error":"JSON body required"},415)
        try:
            length=int(self.headers.get("Content-Length","0"))
            if length<0 or length>14000:raise ValueError("Invalid JSON body size")
            body=json.loads(self.rfile.read(length) or "{}")
            if not isinstance(body,dict):raise ValueError("Expected JSON object")
            self.reply(actions[route](body))
        except (ValueError,RuntimeError,FileNotFoundError) as exc:
            self.reply({"error":str(exc)},400)
        except Exception as exc:self.reply({"error":str(exc)},500)

    def log_message(self,*args):
        return

