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
from yolo_settings import DEFAULT as YOLO_DEFAULT
from shared.sim_speed import save as save_speed, response as speed_response
from shared.web_assets import read_web_asset
from shared.http_responses import send_body, send_json
HERE = Path(__file__).resolve().parents[1]
OUTPUT = HERE.parents[2] / 'evaluation_results/yolo_lab'
COURT_MAP_JS = HERE.parent / "shared" / "court_map.js"

class Handler(BaseHTTPRequestHandler):
    lab: Lab

    def respond(self, code, body, content_type="application/json"):
        if content_type == "application/json":
            return send_json(self, body, status=code)
        payload = body if isinstance(body, bytes) else str(body).encode("utf-8")
        return send_body(self, payload, status=code, content_type=content_type)

    def request_body(self):
        size = int(self.headers.get("Content-Length", "0"))
        if size < 1 or size > 16384:
            raise ValueError("Invalid JSON payload size")
        data = json.loads(self.rfile.read(size))
        if not isinstance(data, dict):
            raise ValueError("Expected a JSON object")
        return data

    def do_GET(self):
        route = urlsplit(self.path).path
        try:
            if route == "/":
                return self.respond(
                    200, read_web_asset(HERE / "index.html"),
                    "text/html; charset=utf-8")
            if route == "/court-map.js":
                return self.respond(
                    200, COURT_MAP_JS.read_bytes(),
                    "application/javascript; charset=utf-8")
            if route == "/api/options":
                return self.respond(200, {
                    "yolo_default": YOLO_DEFAULT,
                    "status": self.lab.status()})
            if route == "/api/sim-speed":
                return self.respond(200, speed_response("yolo", bool(self.lab.processes.get("gazebo") and self.lab.processes["gazebo"].poll() is None)))
            if route == "/api/status":
                return self.respond(200, self.lab.status())
            if route == "/api/preview":
                path = OUTPUT / "preview.jpg"
                if path.is_file() and self.lab.recent_json(OUTPUT / "preview.json"):
                    return self.respond(200, path.read_bytes(), "image/jpeg")
                return self.respond(404, {"error": "Waiting for fresh RGB image"})
            if route == "/api/compare-plot":
                query = parse_qs(urlsplit(self.path).query)
                slot = query.get("slot", [""])[0]
                kind = query.get("kind", [""])[0]
                plot_files = {
                    "confusion": "confusion_matrix.png",
                    "confusion_normalized": "confusion_matrix_normalized.png",
                    "pr": "BoxPR_curve.png",
                    "f1": "BoxF1_curve.png",
                    "precision": "BoxP_curve.png",
                    "recall": "BoxR_curve.png",
                }
                if slot not in ("a", "b") or kind not in plot_files:
                    raise ValueError("Invalid comparison slot or plot kind")
                folder = OUTPUT / "compare" / ("plots_" + slot)
                image = folder / plot_files[kind]
                if not image.is_file() or image.is_symlink():
                    return self.respond(404, {"error": "Validation plot not generated"})
                return self.respond(200, image.read_bytes(), "image/png")
            if route == "/api/compare-frame":
                slot = parse_qs(urlsplit(self.path).query).get("slot", [""])[0]
                if slot not in ("a", "b"):
                    raise ValueError("Select comparison slot a or b")
                folder = OUTPUT / "compare" / ("live_" + slot)
                image = folder / "live.jpg"
                if not image.is_file():
                    return self.respond(404, {"error":"Waiting for live model frame"})
                return self.respond(200, image.read_bytes(), "image/jpeg")
            if route == "/api/live-frame":
                path = OUTPUT / "live/live.jpg"
                if path.is_file():
                    return self.respond(200, path.read_bytes(), "image/jpeg")
                return self.respond(404, {"error": "Live YOLO image not available"})
            if route == "/api/capture-preview":
                # Serve only the currently selected dataset's latest committed
                # labelled frame; never accept a user-supplied filesystem path.
                dataset = self.lab.workflow.current_dataset()
                if dataset is None:
                    raise ValueError("No dataset selected")
                image = dataset / "capture_preview" / "latest.jpg"
                meta = dataset / "capture_preview" / "latest.json"
                if not (image.is_file() and meta.is_file()):
                    return self.respond(404, {"error": "No captured label preview yet"})
                return self.respond(200, image.read_bytes(), "image/jpeg")
            if route == "/api/label-preview":
                name = parse_qs(urlsplit(self.path).query).get("name", [""])[0]
                info = self.lab.workflow.progress()
                if not isinstance(name, str) or name not in info["previews"]:
                    raise ValueError("Select a generated label preview from the inspector")
                dataset = self.lab.workflow.current_dataset()
                source = dataset / "preview" / name
                if not source.is_file():
                    raise ValueError("Requested label preview file does not exist")
                return self.respond(200, source.read_bytes(), "image/jpeg")
            return self.respond(404, {"error": "Unknown route"})
        except (ValueError, OSError, RuntimeError) as exc:
            return self.respond(400, {"error": str(exc)})

    def do_POST(self):
        route = urlsplit(self.path).path
        try:
            body = self.request_body()
            if route == "/api/sim-speed":
                if set(body) != {"max_rtf"}:raise ValueError("Set only max_rtf")
                result={"max_rtf":save_speed("yolo",body["max_rtf"]),
                        "restart_required":True}
            elif route == "/api/config/yolo/save":
                result = self.lab.save_yolo(body)
            elif route == "/api/scene/start":
                if body:
                    raise ValueError("Start uses saved lab YAML, not request values")
                result = self.lab.start()
            elif route == "/api/scene/pose":
                result = self.lab.set_robot_pose(body)
            elif route == "/api/scene/stop":
                if body:
                    raise ValueError("Stop expects empty body")
                result = self.lab.stop()
            elif route == "/api/gui/open":
                if body:
                    raise ValueError("Open GUI expects empty body")
                result = self.lab.open_gui()
            elif route == "/api/gui/close":
                if body:
                    raise ValueError("Close GUI expects empty body")
                result = self.lab.close_gui()
            elif route == "/api/dataset/start":
                if body:
                    raise ValueError("Dataset capture uses saved Camera and YOLO YAML")
                result = self.lab.workflow.start_dataset()
            elif route == "/api/dataset/cancel":
                if body:
                    raise ValueError("Cancel expects an empty request")
                result = self.lab.workflow.cancel_dataset()
            elif route == "/api/dataset/select":
                if set(body) != {"dataset"}:
                    raise ValueError("Select a dataset name from the list")
                result = self.lab.workflow.choose_dataset(body["dataset"])
            elif route == "/api/dataset/rename":
                if set(body) != {"dataset", "new_name"}:
                    raise ValueError("Provide a selected dataset and a new short name")
                with self.lab.lock:
                    result = self.lab.workflow.rename_dataset(
                        body["dataset"], body["new_name"])
            elif route == "/api/dataset/delete":
                if set(body) != {"dataset", "confirm"}:
                    raise ValueError("Provide the exact dataset identifier as confirmation")
                with self.lab.lock:
                    result = self.lab.workflow.delete_dataset(
                        body["dataset"], body["confirm"])
            elif route == "/api/datasets/delete-selected":
                if set(body) != {"datasets", "confirm"}:
                    raise ValueError("Select dataset checkboxes and confirm")
                with self.lab.lock:
                    result = self.lab.workflow.delete_datasets(
                        body["datasets"], body["confirm"])
            elif route == "/api/model/rename":
                if set(body) != {"model", "new_name"}:
                    raise ValueError("Select one managed model and a new name")
                with self.lab.lock:
                    result = self.lab.workflow.rename_model(
                        body["model"], body["new_name"])
            elif route == "/api/model/publish":
                if set(body) != {"model"}:
                    raise ValueError("Select one model to publish")
                with self.lab.lock:
                    result = self.lab.workflow.publish_model(body["model"])
            elif route == "/api/models/delete-selected":
                if set(body) != {"models", "confirm"}:
                    raise ValueError("Select managed models and confirm")
                with self.lab.lock:
                    result = self.lab.workflow.delete_models(
                        body["models"],body["confirm"])
            elif route == "/api/compare/validate":
                if set(body) != {"models","split","device"}:
                    raise ValueError("Pick two models, split and device")
                with self.lab.lock:
                    result = self.lab.workflow.start_compare_validation(
                        body["models"],body["split"],body["device"])
            elif route == "/api/compare/live":
                if set(body) != {"models"}:
                    raise ValueError("Pick two live models")
                with self.lab.lock:
                    result = self.lab.workflow.start_compare_live(body["models"])
            elif route == "/api/compare/stop":
                if body:
                    raise ValueError("Stop comparison takes no parameters")
                with self.lab.lock:
                    result = self.lab.workflow.stop_comparison()
            elif route == "/api/inspect/start":
                if set(body) != {"samples"}:
                    raise ValueError("Specify label-preview sample count")
                result = self.lab.workflow.start_inspect(body["samples"])
            elif route == "/api/train/start":
                if set(body) != {"model", "device"}:
                    raise ValueError("Specify trained model and device")
                result = self.lab.workflow.start_train(body["model"],body["device"])
            elif route == "/api/validate/start":
                if set(body) != {"model", "split", "device"}:
                    raise ValueError("Specify model, split and device")
                result = self.lab.workflow.start_validate(
                    body["model"],body["split"],body["device"])
            elif route == "/api/live/start":
                if set(body) != {"model"}:
                    raise ValueError("Select a model from the picker")
                result = self.lab.workflow.start_live(body["model"])
            elif route == "/api/model/import":
                if set(body) != {"model"}:
                    raise ValueError("Select a pinned original model")
                result = self.lab.workflow.import_model(body["model"])
            elif route == "/api/task/stop":
                if set(body) != {"name"}:
                    raise ValueError("Choose the stage to stop")
                result = self.lab.workflow.stop_task(body["name"])
            else:
                return self.respond(404, {"error": "Unknown route"})
            return self.respond(200, result)
        except (ValueError, OSError, RuntimeError, TypeError, KeyError) as exc:
            return self.respond(400, {"error": str(exc)})

    def log_message(self, *_args):
        return

