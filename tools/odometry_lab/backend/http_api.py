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
from shared.sim_speed import save as save_speed, response as speed_response
from shared.web_assets import read_web_asset
HERE = Path(__file__).resolve().parents[1]

class Handler(BaseHTTPRequestHandler):
    server_version="ScrobotOdometryLab/1.0"
    def send_data(self,status,obj,content_type="application/json"):
        data=obj if isinstance(obj,bytes) else (
            obj.encode("utf-8") if isinstance(obj,str) else
            json.dumps(obj,allow_nan=False).encode("utf-8")
        )
        self.send_response(status)
        self.send_header("Content-Type",content_type)
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("Content-Length",str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def body(self):
        n=int(self.headers.get("Content-Length","0"))
        if not 0<n<=100000:
            raise ValueError("Invalid request size")
        return json.loads(self.rfile.read(n).decode("utf-8"))

    def do_GET(self):
        path=urlsplit(self.path).path
        try:
            if path=="/":
                return self.send_data(200,read_web_asset(HERE/"index.html"),
                                      "text/html; charset=utf-8")
            if path=="/api/sim-speed":
                return self.send_data(200,speed_response("odometry",bool(self.server.lab.proc and self.server.lab.proc.poll() is None)))
            if path=="/api/status":
                return self.send_data(200,self.server.lab.status())
            if path=="/api/result":
                return self.send_data(200,self.server.lab.bridge.node.result() or {})
            return self.send_data(404,{"error":"Unknown route"})
        except (ValueError,OSError,RuntimeError) as exc:
            return self.send_data(400,{"error":str(exc)})

    def do_POST(self):
        path=urlsplit(self.path).path
        try:
            body=self.body()
            lab=self.server.lab
            if path=="/api/sim-speed":
                if set(body)!={"max_rtf"}:raise ValueError("Set only max_rtf")
                result={"max_rtf":save_speed("odometry",body["max_rtf"]),
                        "restart_required":True}
            elif path=="/api/settings":
                result=lab.change_settings(body)
            elif path=="/api/gazebo-gui/open":
                if body != {}:raise ValueError("GUI open expects empty object")
                if not lab.status()["gazebo_alive"]:raise RuntimeError("Start Gazebo before opening its GUI")
                result={"message":lab.gui.open()}
            elif path=="/api/gazebo-gui/close":
                if body != {}:raise ValueError("GUI close expects empty object")
                result={"message":lab.gui.close()}
            elif path=="/api/restart":
                result=lab.restart()
            elif path=="/api/run":
                result=lab.run()
            elif path=="/api/stop":
                lab.bridge.node.abort()
                result={"stopped":True}
            elif path=="/api/save":
                result=lab.save()
            elif path=="/api/config/save":
                if body != {}:
                    raise ValueError("Save Lab YAML uses current validated settings")
                result=lab.save_lab_yaml()
            elif path=="/api/publish":
                if body.get("confirm") is not True:
                    raise ValueError("Publishing requires explicit confirmation")
                result=lab.publish()
            else:
                return self.send_data(404,{"error":"Unknown route"})
            return self.send_data(200,result)
        except (ValueError,TypeError,OSError,RuntimeError,KeyError) as exc:
            return self.send_data(400,{"error":str(exc)})

    def log_message(self,*args):
        pass

