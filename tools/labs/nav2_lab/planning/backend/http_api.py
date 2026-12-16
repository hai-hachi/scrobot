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
from shared.browser_assets import browser_asset
from shared.processes import is_running as running
from shared.sim_speed import get as read_speed, save as save_speed
HERE = Path(__file__).resolve().parents[1]
LAB = HERE.parent
WEB = HERE / 'web'

class Handler(BaseHTTPRequestHandler):
    service=None
    tracking=None
    integration=None

    def shared_speed_status(self):
        """One saved speed cap; each tab reports its own applied world cap."""
        saved = read_speed("nav2")
        planner_applied = (
            self.service.loaded_config.get("simulation", {}).get("max_rtf")
            if running(self.service.stack) and self.service.loaded_config
            else None)
        tracker_applied = (
            self.tracking.applied_rtf if running(self.tracking.stack) else None)
        integration = getattr(self, "integration", None)
        integration_applied = (integration.applied_rtf
                               if integration is not None and running(integration.stack)
                               else None)
        applied = {"planner": planner_applied, "tracker": tracker_applied,
                   "integration": integration_applied}
        return {
            "max_rtf": saved,
            "applied": applied,
            "restart_required": {
                name: value is not None and abs(value - saved) > 1e-6
                for name, value in applied.items()
            },
            "note": (
                "Planner, Tracker and Integration share the saved Gazebo RTF cap. "
                "Each running simulation keeps its launch-time cap until "
                "that tab's simulator is restarted. ROS simulated-Hz targets "
                "and production calibration remain unchanged."
            ),
        }

    def save_shared_speed(self, body):
        if set(body) != {"max_rtf"}:
            raise ValueError("Set only max_rtf")
        save_speed("nav2", body["max_rtf"])
        return self.shared_speed_status()

    def json_reply(self,data,code=200):
        body=json.dumps(data).encode()
        try:
            self.send_response(code)
            self.send_header("Content-Type","application/json; charset=utf-8")
            self.send_header("Cache-Control","no-store")
            self.send_header("X-Content-Type-Options","nosniff")
            self.send_header("Content-Length",str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            self.close_connection = True

    def do_GET(self):
        path=urlparse(self.path).path
        try:
            if path=="/api/integration/config":return self.json_reply(self.integration.config())
            if path=="/api/integration/tracker":return self.json_reply(self.integration.tracker_profile())
            if path=="/api/integration/results":
                batch=parse_qs(urlparse(self.path).query).get("batch",[])
                if len(batch)>1:return self.json_reply({"error":"One batch ID required"},400)
                return self.json_reply(self.integration.results(batch[0] if batch else None))
            if path=="/api/integration/trace":
                names=parse_qs(urlparse(self.path).query).get("name",[])
                if len(names)!=1:return self.json_reply({"error":"One run name required"},400)
                return self.json_reply(self.integration.trace(names[0]))
            if path=="/api/integration/status":return self.json_reply(self.integration.status())
            if path=="/api/tracker/config":return self.json_reply(self.tracking.config())
            if path=="/api/tracker/defaults":return self.json_reply(self.tracking.defaults())
            if path=="/api/tracker/physical-limits":return self.json_reply(self.tracking.physical_limits())
            if path=="/api/tracker/status":return self.json_reply(self.tracking.status())
            if path=="/api/tracker/history":return self.json_reply(self.tracking.history())
            if path=="/api/tracker/history/trace":
                names=parse_qs(urlparse(self.path).query).get("name",[])
                if len(names)!=1:
                    return self.json_reply({"error":"One experiment name is required"},400)
                try:
                    trace=self.tracking.history_trace(names[0])
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(trace)
            if path=="/api/tracker/history/comparison":
                query=parse_qs(urlparse(self.path).query)
                names=query.get("name",[])
                tolerance=query.get("tolerance_m",["0.05"])
                try:
                    if len(tolerance)!=1:
                        raise ValueError("Exactly one convergence tolerance is required")
                    compared=self.tracking.history_comparison(
                        names,float(tolerance[0]))
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(compared)
            if path=="/api/tracker/history/batch-performance":
                query=parse_qs(urlparse(self.path).query)
                batches=query.get("batch",[])
                tolerance=query.get("tolerance_m",["0.05"])
                try:
                    if len(batches)!=1 or len(tolerance)!=1:
                        raise ValueError("One batch ID and tolerance are required")
                    result=self.tracking.batch_performance(batches[0],float(tolerance[0]))
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(result)
            if path=="/api/tracker/history/timeline":
                names=parse_qs(urlparse(self.path).query).get("name",[])
                if len(names)!=1:
                    return self.json_reply({"error":"One experiment name is required"},400)
                try:
                    timeline=self.tracking.history_timeline(names[0])
                except FileNotFoundError as exc:
                    return self.json_reply({"error":str(exc)},404)
                except ValueError as exc:
                    return self.json_reply({"error":str(exc)},400)
                return self.json_reply(timeline)
            if path=="/api/tracker/speed":return self.json_reply(self.tracking.sim_speed())
            if path=="/api/sim-speed":return self.json_reply(self.shared_speed_status())
            if path=="/api/config":return self.json_reply(self.service.config())
            if path=="/api/planners/production":return self.json_reply(self.service.production_planners())
            if path=="/api/scene":return self.json_reply(self.service.scene_status())
            if path=="/api/calibration":return self.json_reply(
                self.service.calibration_status())
            if path=="/api/status":return self.json_reply(self.service.status())
            if path=="/api/history":return self.json_reply(self.service.history())
            asset=browser_asset(path,nav2=True)
            if asset:
                source,mime=asset
                body=source.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type",mime)
                self.send_header("Cache-Control","no-store")
                self.send_header("X-Content-Type-Options","nosniff")
                self.send_header("Content-Length",str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if path=="/lab-rtf.js":
                body=(LAB/"shared"/"rtf_control.js").read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", "application/javascript; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            integration_file={"/integration":"index.html",
                              "/integration/":"index.html",
                              "/integration/index.html":"index.html",
                              "/integration/app.js":"app.js",
                              "/integration/style.css":"style.css"}.get(path)
            if integration_file:
                body=(HERE.parent/"integration"/"web"/integration_file).read_bytes()
                mime={"html":"text/html","js":"application/javascript",
                      "css":"text/css"}[integration_file.split(".")[-1]]
                self.send_response(200)
                self.send_header("Content-Type",mime+"; charset=utf-8")
                self.send_header("Cache-Control","no-store")
                self.send_header("Content-Length",str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            tracker_file={"/tracker":"index.html","/tracker/":"index.html",
                          "/tracker/index.html":"index.html",
                          "/tracker/app.js":"app.js",
                          "/tracker/plotly-basic-3.1.0.min.js":"plotly-basic-3.1.0.min.js",
                          "/tracker/chart_scales.js":"chart_scales.js",
                          "/tracker/timeline_geometry.js":"timeline_geometry.js",
                          "/tracker/math_formulas.js":"math_formulas.js",
                          "/tracker/style.css":"style.css"}.get(path)
            if tracker_file:
                body=(HERE.parent/"tracking"/"web"/tracker_file).read_bytes()
                mime={"html":"text/html","js":"application/javascript",
                      "css":"text/css"}[tracker_file.split(".")[-1]]
                self.send_response(200)
                self.send_header("Content-Type",mime+"; charset=utf-8")
                self.send_header("Cache-Control","no-store")
                self.send_header("Content-Length",str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            filename={"/":"index.html","/index.html":"index.html",
                      "/app.js":"app.js","/style.css":"style.css"}.get(path)
            if not filename:return self.json_reply({"error":"Not found"},404)
            body=(WEB/filename).read_bytes()
            mime={"html":"text/html","js":"application/javascript",
                  "css":"text/css"}[filename.split(".")[-1]]
            self.send_response(200)
            self.send_header("Content-Type",mime+"; charset=utf-8")
            self.send_header("Cache-Control","no-store")
            self.send_header("Content-Length",str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            self.close_connection = True
        except Exception as exc:self.json_reply({"error":str(exc)},500)

    def do_POST(self):
        path=urlparse(self.path).path
        mapping={
            "/api/integration/save":lambda x:self.integration.save(x),
            "/api/integration/start":lambda x:self.integration.start(x),
            "/api/integration/reset":lambda x:self.integration.reset(x),
            "/api/integration/run":lambda x:self.integration.run(x),
            "/api/integration/abort":lambda x:self.integration.abort(),
            "/api/integration/stop":lambda x:self.integration.stop(),
            "/api/integration/history/delete_batch":lambda x:self.integration.delete_batch(x),
            "/api/integration/gazebo/open":lambda x:self.integration.open_gui(),
            "/api/integration/gazebo/close":lambda x:self.integration.close_gui(),
            "/api/integration/rviz/open":lambda x:self.integration.open_rviz(),
            "/api/integration/rviz/close":lambda x:self.integration.close_rviz(),
            "/api/tracker/save":lambda x:{"settings":self.tracking.save(x)},
            "/api/tracker/publish":lambda x:self.tracking.publish_controller(x),
            "/api/tracker/preview":lambda x:self.tracking.preview(x),
            "/api/tracker/speed":lambda x:self.tracking.set_speed(x["max_rtf"]),
            "/api/tracker/start":lambda x:self.tracking.start(x),
            "/api/tracker/reset":lambda x:self.tracking.reset(x),
            "/api/tracker/run":lambda x:self.tracking.run(x),
            "/api/tracker/abort":lambda x:self.tracking.abort(),
            "/api/tracker/stop":lambda x:self.tracking.stop(),
            "/api/tracker/rviz/open":lambda x:self.tracking.open_rviz(),
            "/api/tracker/rviz/close":lambda x:self.tracking.close_rviz(),
            "/api/tracker/gazebo/open":lambda x:self.tracking.open_gui(),
            "/api/tracker/gazebo/close":lambda x:self.tracking.close_gui(),
            "/api/tracker/history/delete":lambda x:self.tracking.delete(x),
            "/api/tracker/history/delete_batch":lambda x:self.tracking.delete_batch(x),
            "/api/tracker/history/clear":lambda x:self.tracking.clear_history(x),
            "/api/sim-speed":lambda x:self.save_shared_speed(x),
            "/api/save":lambda x:{"config":self.service.save(x)},
            "/api/planners/publish":lambda x:self.service.publish_planners(x),
            "/api/scene/save":lambda x:self.service.save_scene(x),
            "/api/scene/load":lambda x:self.service.load_scene(),
            "/api/scene/poses":lambda x:self.service.set_poses(x),
            "/api/start":lambda x:self.service.stack_start(),
            "/api/stop":lambda x:self.service.stop(),
            "/api/plan":lambda x:self.service.trial_start(x),
            "/api/cancel":lambda x:self.service.abort_trial(),
            "/api/history/delete":lambda x:self.service.delete_history(x),
            "/api/history/clear":lambda x:self.service.clear_history(x),
            "/api/gazebo-gui/open":lambda x:self.service.open_gui(),
            "/api/gazebo-gui/close":lambda x:self.service.close_gui(),
            "/api/rviz/open":lambda x:self.service.open_rviz(),
            "/api/rviz/close":lambda x:self.service.close_rviz(),
            "/api/obstacles/add":lambda x:self.service.add_obstacle(x),
            "/api/obstacles/remove":lambda x:self.service.remove_obstacle(x),
            "/api/obstacles/clear":lambda x:self.service.clear_obstacles(),
        }
        if path not in mapping:return self.json_reply({"error":"Not found"},404)
        origin=self.headers.get("Origin","")
        if origin and urlparse(origin).hostname not in ("localhost","127.0.0.1"):
            return self.json_reply({"error":"Cross-origin request blocked"},403)
        if self.headers.get("Content-Type","").split(";")[0].strip()!="application/json":
            return self.json_reply({"error":"JSON body required"},415)
        try:
            length=int(self.headers.get("Content-Length","0"))
            if length<0 or length>16000:
                return self.json_reply({"error":"Invalid request size"},413)
            body=json.loads(self.rfile.read(length) or "{}")
            if not isinstance(body,dict):raise ValueError("Expected JSON object")
            return self.json_reply(mapping[path](body))
        except (ValueError,RuntimeError,FileNotFoundError,subprocess.TimeoutExpired) as exc:
            return self.json_reply({"error":str(exc)},400)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            self.close_connection = True
        except Exception as exc:return self.json_reply({"error":str(exc)},500)

    def log_message(self,*_):
        return

