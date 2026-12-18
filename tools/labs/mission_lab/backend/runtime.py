"""Owned standalone ROS 2/Gazebo runtime for Mission Lab."""
from __future__ import annotations
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time
from tools.labs.shared.processes import stop_process
from tools.labs.shared.sim_speed import cap_world, get as get_speed

ROOT = Path(__file__).resolve().parents[4]
WORLD = ROOT / "src/scrobot_simulation/worlds/badminton_court.sdf"
RESULTS = ROOT / "evaluation_results/mission_lab"
ACTIVE = RESULTS / "_active"
ROS_DOMAIN_ID = 81

class MissionRuntime:
    def __init__(self):
        self.lock = threading.RLock()
        self.process = self.log_handle = None
        self.log_path = self.started_at = self.world_path = None
        self.error = ""

    def _environment(self):
        env = os.environ.copy()
        env.update({"ROS_DOMAIN_ID": str(ROS_DOMAIN_ID),
            "GZ_PARTITION": f"scrobot_mission_lab_{os.getuid()}_{ROS_DOMAIN_ID}",
            "GZ_IP": "127.0.0.1", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"})
        return env

    def start(self, settings):
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                return self.status()
            if shutil.which("ros2") is None:
                raise RuntimeError("ros2 was not found. Source ROS 2 Jazzy and the SCROBOT workspace first.")
            if not os.environ.get("AMENT_PREFIX_PATH"):
                raise RuntimeError("ROS 2 workspace is not sourced. Source install/setup.bash first.")
            if not WORLD.is_file():
                raise RuntimeError(f"Production simulation world is missing: {WORLD}")
            ACTIVE.mkdir(parents=True, exist_ok=True)
            self.world_path = cap_world(WORLD, ACTIVE / "mission_lab_world.sdf", get_speed("mission"))
            RESULTS.mkdir(parents=True, exist_ok=True)
            self.log_path = RESULTS / "mission_lab_runtime.log"
            pose = settings["spawn"]
            command = ["ros2", "launch", "scrobot_bringup", "sim.launch.py",
                "headless:=true", "mission_enabled:=true", "mission_autostart:=false",
                "enable_yolo:=false", "shuttle_count:=0", f"world:={self.world_path}",
                f"robot_x:={pose['x']}", f"robot_y:={pose['y']}", f"robot_yaw:={pose['yaw']}"]
            handle = self.log_path.open("ab", buffering=0)
            try:
                self.process = subprocess.Popen(command, cwd=str(ROOT), env=self._environment(),
                    stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
            except Exception:
                handle.close()
                raise
            self.log_handle = handle
            self.started_at = time.time()
            self.error = ""
            return self.status()

    def stop(self):
        with self.lock:
            if self.process is not None:
                stop_process(self.process, timeouts=(12, 5, 3))
                if self.process.poll() is not None:
                    self.process = None
            if self.log_handle is not None:
                self.log_handle.close()
                self.log_handle = None
            return self.status()

    def status(self):
        with self.lock:
            proc = self.process
            code = proc.poll() if proc is not None else None
            state = "stopped" if proc is None else "running" if code is None else "failed"
            if state == "failed":
                self.error = f"ROS launch exited with status {code}; inspect the runtime log."
            env = self._environment()
            return {"state": state, "pid": proc.pid if proc is not None and code is None else None,
                "exit_code": code, "started_at": self.started_at, "ros_domain_id": ROS_DOMAIN_ID,
                "gazebo_partition": env["GZ_PARTITION"],
                "log": str(self.log_path.relative_to(ROOT)) if self.log_path else None, "error": self.error}

    def log(self, limit=12000):
        if self.log_path is None or not self.log_path.is_file():
            return ""
        with self.log_path.open("rb") as stream:
            stream.seek(max(0, self.log_path.stat().st_size - limit))
            return stream.read().decode("utf-8", errors="replace")

    def close(self):
        self.stop()
