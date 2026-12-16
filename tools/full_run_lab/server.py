#!/usr/bin/env python3
"""SCROBOT Full Run Lab / Case A. Local-only browser experiment manager.

Launches one isolated production Gazebo stack per trial, runs the existing
ApproachTag and Relocalize ROS actions, captures ground truth for scoring only.
"""
from __future__ import annotations

import copy
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, parse_qs

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
from core import CONFIG, DEFAULT, RESULTS, ROOT as REPO, PROVENANCE, atomic_json, court_geometry, scenarios, single_scenario, snapshot_files, validate

PORT = 8775
BRANCH = "Case A - Global Localization"
LOCK = threading.RLock()
STATE = {
    "busy": False, "phase": "idle", "detail": "Ready", "batch": None,
    "index": 0, "total": 0, "run": None,
}
STOP = threading.Event()
PROCESSES = []
LIVE_PATH = None
ACTIVE_ENV = None
GUI_PROC = None


def load_config():
    import yaml
    if not CONFIG.exists():
        return copy.deepcopy(DEFAULT["settings"])
    data = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("schema_version") != 1 or data.get("lab") != "full_run_case_a":
        raise ValueError("Invalid Case A YAML schema")
    return validate(data.get("settings"))


def save_config(settings):
    import yaml
    validated = validate(settings)
    CONFIG.parent.mkdir(parents=True, exist_ok=True)
    tmp = CONFIG.with_suffix(".tmp")
    tmp.write_text(yaml.safe_dump({"schema_version": 1, "lab": "full_run_case_a",
                                  "settings": validated}, sort_keys=False))
    tmp.replace(CONFIG)
    return validated


def source_command(args):
    """Source the same ROS/Jazzy workspace the user uses in Tilix."""
    script = "source /opt/ros/jazzy/setup.bash; "
    script += "if test -f install/setup.bash; then source install/setup.bash; fi; "
    import shlex
    script += "exec " + shlex.join([str(x) for x in args])
    return ["bash", "-lc", script]


def spawn(args, env, logfile):
    f = open(logfile, "a", encoding="utf-8")
    try:
        proc = subprocess.Popen(source_command(args), cwd=REPO, env=env,
                                stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    finally:
        f.close()
    with LOCK:
        PROCESSES.append(proc)
    return proc


def terminate_all():
    global GUI_PROC
    with LOCK:
        processes = list(reversed(PROCESSES))
        PROCESSES.clear()
    for p in processes:
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
    GUI_PROC = None
    for p in processes:
        if p.poll() is None:
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass


def toggle_gazebo():
    global GUI_PROC
    with LOCK:
        if GUI_PROC is not None and GUI_PROC.poll() is None:
            try:
                os.killpg(GUI_PROC.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            GUI_PROC = None
            return {"gui_open": False}
        if not STATE["busy"] or ACTIVE_ENV is None or LIVE_PATH is None:
            raise ValueError("Start a Case A simulation before opening Gazebo")
        log = LIVE_PATH.parent / "gazebo_gui.log"
        GUI_PROC = spawn(["gz", "sim", "-g", "-v", "3"], ACTIVE_ENV, log)
        return {"gui_open": True}


def current_live():
    if LIVE_PATH is not None and LIVE_PATH.is_file():
        try:
            return json.loads(LIVE_PATH.read_text(encoding="utf-8"))
        except (ValueError, OSError):
            pass
    return {}


def configure_world(active, rtf):
    src = REPO / "src/scrobot_simulation/worlds/badminton_court.sdf"
    if not src.is_file():
        raise RuntimeError("Missing source Gazebo badminton court SDF")
    data = src.read_text(encoding="utf-8")
    modified, count = re.subn(r"<real_time_factor>[^<]+</real_time_factor>",
                              f"<real_time_factor>{rtf:.3f}</real_time_factor>", data, count=1)
    if count != 1:
        raise RuntimeError("Unable to set lab-only RTF without editing production world")
    dest = active / "case_a_world.sdf"
    dest.write_text(modified, encoding="utf-8")
    return dest


def set_state(**values):
    with LOCK:
        STATE.update(values)


def run_batch(settings, single):
    global LIVE_PATH, ACTIVE_ENV
    batch = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:6]
    folder = RESULTS / batch
    folder.mkdir(parents=True, exist_ok=False)
    trials = scenarios(settings)
    if single:
        trials = [single_scenario(settings)]
    if not trials:
        set_state(busy=False, phase="error", detail="Select at least one checked spawn preset")
        return
    manifest = {
        "name": batch, "case": "A", "settings": settings,
        "sources": snapshot_files(), "scenarios": trials,
        "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }
    atomic_json(folder / "manifest.json", manifest)
    set_state(batch=batch, total=len(trials), index=0, phase="starting")
    summaries = []
    try:
        for i, pose in enumerate(trials):
            if STOP.is_set():
                break
            directory = folder / f"run_{pose['index']:03d}"
            directory.mkdir()
            atomic_json(directory / "pose.json", pose)
            LIVE_PATH = directory / "live.json"
            env = os.environ.copy()
            env["ROS_DOMAIN_ID"] = "84"
            env["GZ_PARTITION"] = "scrobot_case_a_" + uuid.uuid4().hex[:12]
            ACTIVE_ENV = env
            env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(filter(None, [
                str(REPO / "src/scrobot_simulation/models"), env.get("GZ_SIM_RESOURCE_PATH", "")]))
            world = configure_world(directory, settings["rtf"])
            set_state(index=i + 1, run=pose, phase="starting",
                      detail="Launching a fresh ROS/Gazebo stack")
            launch_args = [
                "ros2", "launch", "scrobot_bringup", "sim.launch.py",
                "headless:=true", "mission_enabled:=false", "enable_yolo:=false",
                "use_magnetometer:=true",
                f"world:={world}", f"robot_x:={pose['x']}",
                f"robot_y:={pose['y']}", "robot_z:=0.003",
                f"robot_yaw:={pose['yaw_deg'] * 3.141592653589793 / 180}",
            ]
            try:
                stack = spawn(launch_args, env, directory / "stack.log")
                # The global localization launch is separate from mission_enabled;
                # mission is deliberately never started in Case A.
                localizer = spawn(["ros2", "launch", "scrobot_localization",
                                   "global_localization.launch.py",
                                   "use_sim_time:=true",
                                   "tag_control_strategy:=main_branch"],
                                  env, directory / "localizer.log")
                worker = spawn(["python3", str(HERE / "trial.py"),
                                "--settings", json.dumps(settings, separators=(",", ":")),
                                "--output", str(LIVE_PATH)],
                               env, directory / "trial.log")
                start = time.monotonic()
                # A true Gazebo RTF may be below requested cap; wall watchdog
                # is deliberately generous and not used for performance metrics.
                wall_limit = 130 + settings["timeout_sim_sec"] / settings["rtf"] * 4
                while not STOP.is_set():
                    if worker.poll() is not None:
                        break
                    if stack.poll() is not None or localizer.poll() is not None:
                        raise RuntimeError("ROS/Gazebo stack stopped unexpectedly")
                    if time.monotonic() - start > wall_limit:
                        raise TimeoutError("Wall-clock watchdog: stalled simulation")
                    status = current_live()
                    if status.get("phase"):
                        set_state(phase=status["phase"], detail=status.get("detail", ""))
                    time.sleep(.25)
                if STOP.is_set():
                    summary = {"status": "canceled", "reason": "User requested stop"}
                else:
                    status = current_live()
                    summary = status.get("result") or {
                        "status": "error", "reason": "Worker ended without result"}
            except Exception as exc:
                summary = {"status": "error", "reason": str(exc)}
            finally:
                terminate_all()
            summary["pose"] = pose
            summaries.append(summary)
            atomic_json(directory / "summary.json", summary)
            atomic_json(folder / "summary.json", {"name": batch, "runs": summaries})
        set_state(phase="canceled" if STOP.is_set() else "finished",
                  detail=f"Saved {len(summaries)} run(s) to {batch}")
    except Exception as exc:
        set_state(phase="error", detail=str(exc))
    finally:
        terminate_all()
        LIVE_PATH = None
        ACTIVE_ENV = None
        set_state(busy=False)
        STOP.clear()


def start_batch(settings, single=False):
    settings = validate(settings)
    if type(single) is not bool:
        raise ValueError("single must be true or false")
    if not single and not scenarios(settings):
        raise ValueError("Check at least one spawn preset before running a batch")
    with LOCK:
        if STATE["busy"]:
            raise ValueError("A Case A experiment is already running")
        STOP.clear()
        STATE.update(busy=True, phase="queued", detail="Preparing experiments",
                     index=0, total=0, batch=None, run=None)
    threading.Thread(target=run_batch, args=(settings, single), daemon=True).start()


def results():
    if not RESULTS.exists():
        return []
    out = []
    for folder in sorted(RESULTS.iterdir(), reverse=True):
        if not folder.is_dir() or not (folder / "manifest.json").is_file():
            continue
        try:
            manifest = json.loads((folder / "manifest.json").read_text())
            summary = json.loads((folder / "summary.json").read_text()) if (folder / "summary.json").exists() else {}
            out.append({"name": folder.name, "created_utc": manifest["created_utc"],
                        "settings": manifest["settings"], "runs": summary.get("runs", [])})
        except (ValueError, KeyError, OSError):
            continue
        if len(out) >= 100:
            break
    return out


# Inspector endpoints only accept an exact saved batch and numbered run.
_BATCH_ID = re.compile(r"[0-9]{8}_[0-9]{6}_[0-9a-f]{6}\Z")


def saved_run_directory(query):
    batch = query.get("batch", [""])[0]
    run = query.get("run", [""])[0]
    if not _BATCH_ID.fullmatch(batch) or not re.fullmatch(r"[0-9]{1,3}", run):
        raise ValueError("Invalid saved run reference")
    number = int(run)
    if not 1 <= number <= 200:
        raise ValueError("Invalid run number")
    folder = RESULTS / batch / f"run_{number:03d}"
    if not (RESULTS / batch / "manifest.json").is_file() or not folder.is_dir():
        raise FileNotFoundError("Saved run not found")
    return folder


class Handler(BaseHTTPRequestHandler):
    def reply(self, payload, code=200):
        data = json.dumps(payload, allow_nan=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        url = urlsplit(self.path)
        path = url.path
        query = parse_qs(url.query)
        if path in {"/api/trace", "/api/log"}:
            try:
                folder = saved_run_directory(query)
                if path == "/api/trace":
                    trace = folder / "live.json"
                    if not trace.is_file():
                        raise FileNotFoundError("No recorded telemetry for this run")
                    return self.reply(json.loads(trace.read_text(encoding="utf-8")))
                source = query.get("source", ["trial"])[0]
                if source not in {"stack", "localizer", "trial", "gazebo_gui"}:
                    raise ValueError("Unknown log source")
                logfile = folder / (source + ".log")
                if not logfile.is_file():
                    return self.reply({"source": source, "text": "No log recorded."})
                with logfile.open("rb") as stream:
                    stream.seek(0, os.SEEK_END)
                    stream.seek(max(0, stream.tell() - 120000))
                    data = stream.read().decode("utf-8", errors="replace")
                return self.reply({"source": source, "text": data})
            except (ValueError, FileNotFoundError) as exc:
                return self.reply({"error": str(exc)}, 404)
        if path == "/api/status":
            with LOCK:
                payload = copy.deepcopy(STATE)
            payload["live"] = current_live()
            payload["gui_open"] = GUI_PROC is not None and GUI_PROC.poll() is None
            return self.reply(payload)
        if path == "/api/geometry":
            try:
                return self.reply(court_geometry())
            except (ValueError, OSError, KeyError) as exc:
                return self.reply({"error": str(exc)}, 500)
        if path == "/api/config":
            try:
                return self.reply({"settings": load_config(), "provenance": snapshot_files()})
            except Exception as exc:
                return self.reply({"error": str(exc)}, 500)
        if path == "/api/preview":
            import yaml
            source = query.get("source", ["lab"])[0]
            if source == "lab":
                candidate = CONFIG
                label = "tools/configs/labs/full_run_case_a.yaml"
            elif source in PROVENANCE:
                candidate = REPO / source
                label = source
            else:
                return self.reply({"error": "Unsupported config source"}, 400)
            if not candidate.is_file():
                return self.reply({"source": label, "text": "Source file is missing."})
            return self.reply({"source": label, "text": candidate.read_text(encoding="utf-8")[:180000]})
        if path == "/api/results":
            return self.reply(results())
        if path == "/":
            path = "/index.html"
        name = path.lstrip("/")
        shared = {
            "nav2-base.css": REPO / "tools/nav2_lab/planning/web/style.css",
            "plotly-basic.min.js": REPO / "tools/nav2_lab/tracking/web/plotly-basic-3.1.0.min.js",
        }
        if name in shared:
            file = shared[name]
        elif name in {"index.html", "app.js", "style.css"}:
            file = HERE / "web" / name
        else:
            return self.send_error(404)
        if not file.is_file():
            return self.send_error(404)
        mime = "text/html" if name.endswith("html") else "text/javascript" if name.endswith("js") else "text/css"
        data = file.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        # Browser's same-origin requests only; no cross-origin write access.
        origin = self.headers.get("Origin", "")
        if origin not in {"", f"http://127.0.0.1:{PORT}", f"http://localhost:{PORT}"}:
            return self.reply({"error": "Cross-origin changes are not allowed"}, 403)
        if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            return self.reply({"error": "Expected application/json"}, 415)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 <= size <= 200000:
                raise ValueError("Invalid request length")
            data = json.loads(self.rfile.read(size))
            path = urlsplit(self.path).path
            if path == "/api/config":
                with LOCK:
                    if STATE["busy"]:
                        raise ValueError("Cannot save configuration during a batch")
                return self.reply({"settings": save_config(data["settings"])})
            if path == "/api/start":
                start_batch(data["settings"], data.get("single", False))
                return self.reply({"started": True})
            if path == "/api/gazebo":
                return self.reply(toggle_gazebo())
            if path == "/api/stop":
                STOP.set()
                set_state(detail="Stopping at current run")
                return self.reply({"stopping": True})
            return self.reply({"error": "Unknown endpoint"}, 404)
        except (ValueError, TypeError, KeyError) as exc:
            return self.reply({"error": str(exc)}, 400)
        except Exception as exc:
            return self.reply({"error": str(exc)}, 500)

    def log_message(self, fmt, *args):
        return


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print(f"SCROBOT Full Run Lab - Case A: http://127.0.0.1:{PORT}", flush=True)
    if not args.no_browser:
        threading.Timer(.5, lambda: webbrowser.open(f"http://127.0.0.1:{PORT}")).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        STOP.set()
        terminate_all()
        server.server_close()


if __name__ == "__main__":
    main()
