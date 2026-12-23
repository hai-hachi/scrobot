#!/usr/bin/env python3
"""SCROBOT Mesh Lab: native Gazebo inspection + optional RViz + benchmarks."""
from __future__ import annotations

import argparse
from collections import deque
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
from urllib.parse import urlparse
import webbrowser
import sys

# Allow direct invocation: python3 tools/labs/mesh_lab/server.py
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from tools.labs.shared.lab_ui import GazeboGUI, log_tail as lab_log_tail
from tools.labs.shared.web_assets import read_web_asset
from tools.labs.shared.experiment_results import run_metadata, write_result
from tools.labs.shared.processes import stop_process
from tools.labs.shared.python_env import lab_python_environment
from tools.labs.shared.runtime_status import runtime_status
from tools.labs.shared.sim_speed import get as read_speed, save as save_speed, cap_world, response as speed_response
from tools.labs.mesh_lab.audit import audit
from tools.labs.mesh_lab.scene import build_world
from tools.labs.mesh_lab.settings import DEFAULTS, ROOT, read_lighting, read_settings, save_settings, validate

WORLD_FILE = ROOT / "src/scrobot_simulation/worlds/badminton_court.sdf"
HTML_FILE = Path(__file__).resolve().parents[1] / "web/index.html"
RESULT_DIR = ROOT / "evaluation_results/mesh_lab"
WORLD_NAME = "badminton_court"


def local_environment():
    return lab_python_environment(ROOT, overrides={
        "GZ_IP": "127.0.0.1",
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "ROS_LOCALHOST_ONLY": None,
    })




def proc_stats(pid):
    """Linux /proc direct process sample; missing metrics are null, not zero."""
    try:
        stat = Path(f"/proc/{pid}/stat").read_text()
        tail = stat[stat.rfind(")") + 2:].split()
        # After the executable name: fields 3 onwards; utime 14, stime 15.
        ticks = int(tail[11]) + int(tail[12])
        rss = int(tail[21]) * os.sysconf("SC_PAGE_SIZE") / 1048576
        return {"ticks": ticks, "rss_mib": round(rss, 2)}
    except (OSError, IndexError, ValueError):
        return None


def pid_and_descendants(root_pid):
    """Include gazebo child processes, ros2 launch and controllers."""
    nodes = {root_pid}
    for _ in range(8):
        new = set(nodes)
        for pid in list(nodes):
            try:
                children = Path(f"/proc/{pid}/task/{pid}/children").read_text().split()
                new.update(int(p) for p in children)
            except (OSError, ValueError):
                continue
        if new == nodes:
            break
        nodes = new
    return nodes


from tools.labs.mesh_lab.backend.experiments import BenchmarkMixin


class Runtime(BenchmarkMixin):
    def __init__(self, root: Path, launch=False, result_dir=None, *, subscribe_stats=True):
        self.result_dir = RESULT_DIR if result_dir is None else result_dir
        self.lock = threading.RLock()
        self.settings = read_settings()
        self.lighting = read_lighting()
        self.workdir = root
        self.proc = None
        self.started_at = None
        self.started_monotonic = None
        self.rviz = None
        self.gui = GazeboGUI(root / "gazebo_gui.log", env=local_environment())
        self.logs = {}
        self.stats = deque(maxlen=2400)
        self.last_stats_at = None
        self.last_sim_seconds = None
        self.last_wall_at = None
        self.sim_rtf = None
        self.benchmark = None
        self.result = None
        self.prev_cpu = None
        self.gpu_cache = None
        self.gpu_cached_at = 0
        self.errors = deque(maxlen=10)
        self.gz_node = None
        if subscribe_stats:
            try:
                from gz.transport13 import Node
                from gz.msgs10.world_stats_pb2 import WorldStatistics
                self.gz_node = Node()
                self.gz_node.subscribe(
                    WorldStatistics, f"/world/{WORLD_NAME}/stats", self.on_world_stats)
            except ImportError:
                self.errors.append("Gazebo Python transport unavailable; RTF will show as unavailable")
        if launch:
            self.start()

    def on_world_stats(self, msg):
        now = time.monotonic()
        sim = float(msg.sim_time.sec) + float(msg.sim_time.nsec) / 1e9
        with self.lock:
            if self.last_sim_seconds is not None and self.last_wall_at is not None:
                dt = now - self.last_wall_at
                if dt > .05 and sim >= self.last_sim_seconds:
                    self.sim_rtf = (sim - self.last_sim_seconds) / dt
            self.last_sim_seconds = sim
            self.last_wall_at = now
            self.last_stats_at = now

    def command(self):
        s = self.settings
        if s["model"] == "shuttle":
            # No robot, controllers, depth sensors or bridge process needed.
            return ["ros2", "launch", "scrobot_simulation", "gazebo.launch.py",
                    f"world:={self.workdir / 'mesh_lab_world.sdf'}",
            "headless:=true", "gz_verbosity:=2"]
        return [
            "ros2", "launch", "scrobot_simulation", "simulation.launch.py",
            f"world:={self.workdir / 'mesh_lab_world.sdf'}",
            "x:=2.0", "y:=3.05", "z:=0.003", "yaw:=3.141592653589793",
            "robot_visual_mode:=" + s["robot_visual_mode"],
            "enable_magnetometer:=false",
            "enable_depth_camera:=" + str(s["depth_camera"]).lower(),
            "headless:=true", "gz_verbosity:=2",
        ]

    def start(self, settings=None):
        if settings is not None:
            self.settings = validate(settings)
        if self.proc and self.proc.poll() is None:
            return "Mesh Lab simulation is already running"
        worldfile = self.workdir / "mesh_lab_world.sdf"
        worldfile.write_text(build_world(WORLD_FILE, self.lighting, self.settings))
        cap_world(worldfile, worldfile, read_speed("mesh"))
        log = (self.workdir / "gazebo.log").open("a")
        self.logs["gazebo"] = log
        self.started_at = time.time()
        self.started_monotonic = time.monotonic()
        self.proc = subprocess.Popen(self.command(), stdout=log,
                                     stderr=subprocess.STDOUT,
                                     start_new_session=True, env=local_environment())
        self.reset_measurements()
        return "Mesh Lab simulation started"

    def stop(self):
        # Cancellation on restart/shutdown never leaves an orphan recorder.
        with self.lock:
            self.benchmark = None
        self.gui.close()
        for name in ("rviz", "proc"):
            proc = getattr(self, name)
            if proc is not None:
                timeouts = (5, 2, 1) if name == "rviz" else (8, 3, 3)
                stop_process(proc, timeouts=timeouts)
            setattr(self, name, None)
        for fh in self.logs.values():
            fh.close()
        self.logs.clear()

    def restart(self, settings):
        updated = validate(settings)
        # Check generated world before shutting down the working Gazebo process.
        generated = build_world(WORLD_FILE, self.lighting, updated)
        self.stop()
        self.settings = updated
        (self.workdir / "mesh_lab_world.sdf").write_text(generated)
        self.start()

    def open_rviz(self):
        if self.settings["model"] == "shuttle":
            raise ValueError("RViz robot-model inspection requires robot or both mode")
        if self.rviz and self.rviz.poll() is None:
            return "RViz already running"
        log = (self.workdir / "rviz.log").open("a")
        self.logs["rviz"] = log
        # Use an isolated RViz config with no navigation displays.
        config = Path(__file__).resolve().parents[1] / "mesh.rviz"
        self.rviz = subprocess.Popen(
            ["rviz2", "-d", str(config), "--ros-args", "-p", "use_sim_time:=true"],
            stdout=log, stderr=subprocess.STDOUT,
            env=local_environment(), start_new_session=True,
        )
        return "RViz launched; robot description/TF use existing simulation publishers"

    def close_rviz(self):
        if self.rviz is not None:
            stop_process(self.rviz, timeouts=(5, 2, 1))
        self.rviz = None
        log = self.logs.pop("rviz", None)
        if log:
            log.close()
        return "RViz closed"

    def reset_measurements(self):
        self.stats.clear()
        self.prev_cpu = None
        self.last_sim_seconds = None
        self.last_wall_at = None
        self.sim_rtf = None
        self.benchmark = None
        self.result = None

    def gpu(self):
        now = time.monotonic()
        if now - self.gpu_cached_at < 2:
            return self.gpu_cache
        self.gpu_cached_at = now
        self.gpu_cache = None
        try:
            p = subprocess.run(
                ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used",
                 "--format=csv,noheader,nounits"],
                capture_output=True, text=True, timeout=2, check=False)
            if p.returncode == 0 and p.stdout.strip():
                util, memory = [float(x.strip()) for x in p.stdout.splitlines()[0].split(",")[:2]]
                self.gpu_cache = {"util_percent": util, "memory_mib": memory,
                                  "scope": "whole GPU, not Gazebo-only"}
        except (OSError, ValueError, subprocess.TimeoutExpired):
            pass
        return self.gpu_cache

    def sample(self):
        now = time.monotonic()
        if self.proc is None or self.proc.poll() is not None:
            return {"at": now, "rtf": None, "cpu_percent": None,
                    "rss_mib": None, "gpu": None}
        pids = pid_and_descendants(self.proc.pid)
        metrics = [proc_stats(pid) for pid in pids]
        metrics = [m for m in metrics if m]
        ticks = sum(m["ticks"] for m in metrics)
        rss = sum(m["rss_mib"] for m in metrics)
        cpu = None
        if self.prev_cpu:
            previous_at, previous_ticks = self.prev_cpu
            dt = now - previous_at
            if dt > .1:
                cpu = round(max(0, (ticks - previous_ticks) /
                                    (os.sysconf("SC_CLK_TCK") * dt) * 100), 1)
        self.prev_cpu = now, ticks
        gpu = self.gpu()
        rtf = round(self.sim_rtf, 3) if self.last_stats_at and now-self.last_stats_at < 4 and self.sim_rtf is not None else None
        item = {"at": now, "rtf": rtf, "cpu_percent": cpu, "rss_mib": round(rss, 1),
                "gpu": gpu}
        self.stats.append(item)
        return item

    def status(self):
        with self.lock:
            # Status is observational: sampling and completion are owned by
            # _record_benchmark, not by HTTP request frequency.
            item = self.sample()
            gazebo_running = self.proc is not None and self.proc.poll() is None
            stats_fresh = (
                self.last_stats_at is not None
                and time.monotonic() - self.last_stats_at < 4.0
            )
            runtime_contract = runtime_status(
                self.proc,
                started_at=self.started_at,
                started_monotonic=self.started_monotonic,
                checks={
                    "world_statistics": {
                        "ready": stats_fresh,
                        "required": self.gz_node is not None,
                        "message": "Waiting for fresh Gazebo world statistics.",
                    },
                },
                error="; ".join(self.errors) if self.errors else None,
                log_ref=self.workdir / "gazebo.log",
                startup_timeout_s=45.0,
            )
            return {
                "runtime_contract": runtime_contract,
                "gazebo_running": gazebo_running,
                "rviz_running": self.rviz is not None and self.rviz.poll() is None,
                "gazebo_gui": self.gui.status(),
                "logs": {"gazebo": lab_log_tail(self.workdir / "gazebo.log"),
                         "gazebo_gui": lab_log_tail(self.gui.log_path),
                         "rviz": lab_log_tail(self.workdir / "rviz.log")},
                "settings": self.settings, "sample": item,
                "benchmark": {
                    "elapsed": round(time.monotonic()-self.benchmark["start"], 1),
                    "duration": self.benchmark["duration"],
                    "samples": len(self.benchmark["samples"]),
                } if self.benchmark else None,
                "result": self.result, "errors": list(self.errors),
            }


