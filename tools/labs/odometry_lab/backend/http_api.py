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
from shared.http_responses import send_body, send_json
HERE = Path(__file__).resolve().parents[1]

class Handler(BaseHTTPRequestHandler):
    server_version="ScrobotOdometryLab/1.0"
    def send_data(self,status,obj,content_type="application/json"):
        if isinstance(obj,bytes):
            return send_body(self,obj,status=status,content_type=content_type)
        if isinstance(obj,str):
            return send_body(self,obj.encode("utf-8"),status=status,content_type=content_type)
        return send_json(self,obj,status=status,allow_nan=False,ensure_ascii=False)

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
            if path=="/api/config/load":
                return self.send_data(200,self.server.lab.load_lab_config())
            if path=="/api/result":
                result=self.server.lab.bridge.node.result() if self.server.lab.bridge is not None else None
                return self.send_data(200,result or {})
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
            elif path=="/api/pipeline/current":
                result={"pipeline":lab.change_pipeline(body)}
            elif path=="/api/gazebo-gui/open":
                if body != {}:raise ValueError("GUI open expects empty object")
                if not lab.status()["gazebo_alive"]:raise RuntimeError("Start Gazebo before opening its GUI")
                result={"message":lab.gui.open()}
            elif path=="/api/gazebo-gui/close":
                if body != {}:raise ValueError("GUI close expects empty object")
                result={"message":lab.gui.close()}
            elif path=="/api/restart":
                result=lab.restart()
            elif path=="/api/simulation/start":
                result=lab.start_simulation()
            elif path=="/api/simulation/stop":
                result=lab.stop_simulation()
            elif path=="/api/simulation/restart":
                result=lab.restart()
            elif path=="/api/run":
                result=lab.run()
            elif path=="/api/stop":
                if lab.bridge is not None:
                    lab.bridge.node.abort()
                result={"aborted":lab.bridge is not None}
            elif path=="/api/save":
                result=lab.save()
            elif path=="/api/config/save":
                if body and set(body)!={"pipeline"}:
                    raise ValueError("Save Lab YAML accepts only the current pipeline")
                result=lab.save_lab_yaml(body.get("pipeline"))
            elif path=="/api/pipeline/batch":
                result=lab.save_pipeline_batch(body)
            elif path=="/api/pipeline/batch/run":
                if body != {}:
                    raise ValueError("Pipeline batch run expects an empty object")
                result=lab.run_selected_batch()
            elif path=="/api/pipeline/publish":
                if body.get("confirm") is not True:
                    raise ValueError("Publishing a pipeline requires explicit confirmation")
                result=lab.publish_pipeline(body.get("config_id"))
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

