"""Lab HTTP transport; preserve existing endpoint contracts."""
from __future__ import annotations
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlsplit
import json
import yaml
from shared.sim_speed import save as save_speed, response as speed_response
from shared.web_assets import read_web_asset
from shared.http_responses import send_body, send_json
HERE = Path(__file__).resolve().parents[1]
MAX_JSON_BODY_BYTES=4*1024*1024


class RequestTooLargeError(ValueError):
    """The client sent a JSON request larger than the local API permits."""


class Handler(BaseHTTPRequestHandler):
    server_version="ScrobotOdometryLab/1.0"
    def send_data(self,status,obj,content_type="application/json"):
        if isinstance(obj,bytes):
            return send_body(self,obj,status=status,content_type=content_type)
        if isinstance(obj,str):
            return send_body(self,obj.encode("utf-8"),status=status,content_type=content_type)
        return send_json(self,obj,status=status,allow_nan=False,ensure_ascii=False)

    def _local_request_allowed(self):
        port=self.server.server_port
        allowed_hosts={f"127.0.0.1:{port}",f"localhost:{port}"}
        host=self.headers.get("Host","")
        if host not in allowed_hosts:
            self.send_data(403,{"error":"Localhost Host header required"})
            return False
        origin=self.headers.get("Origin")
        if origin:
            parsed=urlsplit(origin)
            if (parsed.scheme!="http" or parsed.netloc not in allowed_hosts or
                    parsed.path not in ("","/") or parsed.query or parsed.fragment):
                self.send_data(403,{"error":"Cross-origin request denied"})
                return False
        return True

    def body(self):
        try:
            n=int(self.headers.get("Content-Length","0"))
        except (TypeError,ValueError) as exc:
            raise ValueError("Invalid Content-Length header") from exc
        if n<=0:
            raise ValueError("A JSON request body is required")
        if n>MAX_JSON_BODY_BYTES:
            self.close_connection=True
            raise RequestTooLargeError(
                f"Request body exceeds the {MAX_JSON_BODY_BYTES//(1024*1024)} MiB limit"
            )
        payload=self.rfile.read(n)
        if len(payload)!=n:
            raise ValueError("Request body ended before Content-Length bytes were received")
        try:
            body=json.loads(payload.decode("utf-8"))
        except (UnicodeDecodeError,json.JSONDecodeError) as exc:
            raise ValueError("Request body must be valid UTF-8 JSON") from exc
        if not isinstance(body,dict):
            raise ValueError("Request body must be a JSON object")
        return body

    def do_GET(self):
        if not self._local_request_allowed():
            return
        path=urlsplit(self.path).path
        try:
            if path=="/":
                return self.send_data(200,read_web_asset(HERE/"index.html"),
                                      "text/html; charset=utf-8")
            if path=="/api/sim-speed":
                return self.send_data(200,speed_response("odometry",bool(self.server.lab.proc and self.server.lab.proc.poll() is None)))
            if path=="/api/status":
                return self.send_data(200,self.server.lab.status())
            if path=="/api/pipeline/batch":
                return self.send_data(200,self.server.lab.pipeline_batch_snapshot())
            if path=="/api/pipeline/batch/results":
                return self.send_data(200,self.server.lab.pipeline_batch_results_snapshot())
            if path=="/api/config/load":
                return self.send_data(200,self.server.lab.load_lab_config())
            if path=="/api/result":
                return self.send_data(200,self.server.lab.result())
            return self.send_data(404,{"error":"Unknown route"})
        except (ValueError,OSError,RuntimeError,TypeError,AttributeError,KeyError,yaml.YAMLError) as exc:
            return self.send_data(400,{"error":str(exc)})

    def do_POST(self):
        if not self._local_request_allowed():
            return
        content_type=self.headers.get("Content-Type","").split(";",1)[0].strip().lower()
        if content_type!="application/json":
            return self.send_data(415,{"error":"Content-Type must be application/json"})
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
                if body:raise ValueError("Restart expects an empty object")
                result=lab.restart()
            elif path=="/api/simulation/start":
                if body:raise ValueError("Simulation start expects an empty object")
                result=lab.start_simulation()
            elif path=="/api/simulation/stop":
                if body:raise ValueError("Simulation stop expects an empty object")
                result=lab.stop_simulation()
            elif path=="/api/simulation/restart":
                if body:raise ValueError("Simulation restart expects an empty object")
                result=lab.restart()
            elif path=="/api/run":
                if body:raise ValueError("Run expects an empty object")
                result=lab.run()
            elif path=="/api/stop":
                if body:raise ValueError("Stop expects an empty object")
                result=lab.abort_experiment()
            elif path=="/api/save":
                if body:raise ValueError("Save result expects an empty object")
                result=lab.save()
            elif path=="/api/config/save":
                if body and set(body)!={"pipeline"}:
                    raise ValueError("Save Lab YAML accepts only the current pipeline")
                result=lab.save_lab_yaml(body.get("pipeline"))
            elif path=="/api/pipeline/batch/add":
                if set(body)!={"config"}:
                    raise ValueError("Batch add expects only a config object")
                result=lab.add_pipeline_configuration(body["config"])
            elif path=="/api/pipeline/batch/remove":
                if set(body)!={"config_id"}:
                    raise ValueError("Batch remove expects only config_id")
                result=lab.remove_pipeline_configuration(body["config_id"])
            elif path=="/api/pipeline/batch/select":
                if set(body)!={"config_id","selected"}:
                    raise ValueError("Batch selection expects config_id and selected")
                result=lab.select_pipeline_configuration(
                    body["config_id"],body["selected"]
                )
            elif path=="/api/pipeline/batch":
                result=lab.save_pipeline_batch(body)
            elif path=="/api/pipeline/batch/run":
                if body != {}:
                    raise ValueError("Pipeline batch run expects an empty object")
                result=lab.run_selected_batch()
            elif path=="/api/pipeline/publish":
                if set(body)!={"confirm","config_id"} or body["confirm"] is not True:
                    raise ValueError("Pipeline publish expects config_id and explicit confirmation")
                if not isinstance(body["config_id"],str):
                    raise ValueError("config_id must be a string")
                result=lab.publish_pipeline(body["config_id"])
            elif path=="/api/publish":
                if set(body)!={"confirm"} or body["confirm"] is not True:
                    raise ValueError("Publish expects only explicit confirmation")
                result=lab.publish()
            else:
                return self.send_data(404,{"error":"Unknown route"})
            return self.send_data(200,result)
        except RequestTooLargeError as exc:
            return self.send_data(413,{"error":str(exc)})
        except (ValueError,TypeError,OSError,RuntimeError,KeyError,AttributeError,yaml.YAMLError) as exc:
            return self.send_data(400,{"error":str(exc)})

    def log_message(self,*args):
        pass

