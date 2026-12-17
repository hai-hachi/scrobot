"""Mesh benchmark recording, independent of HTTP polling."""
from datetime import datetime, timezone
import threading
import time
from tools.labs.shared.experiment_results import run_metadata, write_result


class BenchmarkMixin:
    def begin_benchmark(self):
        if self.benchmark is not None:
            raise ValueError("Benchmark already running")
        if self.proc is None or self.proc.poll() is not None:
            raise ValueError("Gazebo is not running")
        if self.rviz and self.rviz.poll() is None:
            raise ValueError("Close RViz before benchmarking")
        if self.gui.running:
            raise ValueError("Close Gazebo GUI before benchmarking")
        duration = self.settings["benchmark_seconds"]
        self.benchmark = {"start": time.monotonic(), "duration": duration,
                          "samples": [], "settings": dict(self.settings),
                          "lighting": dict(self.lighting)}
        self.result = None
        # The recorder is independent of GET /api/status and browser tabs.
        # The outer POST already owns self.lock; the worker acquires it only
        # after the request has returned. Do not start duplicate workers.
        job = self.benchmark
        recorder = threading.Thread(target=self._record_benchmark,
                                    args=(job,), daemon=True,
                                    name="mesh-benchmark-recorder")
        recorder.start()
        return f"Sampling {duration} seconds; recording continues if the browser tab is hidden"

    def _record_benchmark(self, job):
        while True:
            time.sleep(0.25)
            with self.lock:
                if self.benchmark is not job:
                    return
                try:
                    job["samples"].append(self.sample())
                    if time.monotonic() - job["start"] >= job["duration"]:
                        self.finish_benchmark()
                        return
                except Exception as exc:
                    self.errors.append("Benchmark recorder failed: " + str(exc))
                    self.benchmark = None
                    return

    @staticmethod
    def average(samples, key):
        values = [v[key] for v in samples if v[key] is not None]
        return round(sum(values)/len(values), 3) if values else None

    def finish_benchmark(self):
        job = self.benchmark
        if not job:
            return
        samples = job["samples"]
        result = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "settings": job["settings"], "saved_lighting": job["lighting"],
            "duration_seconds": job["duration"], "sample_count": len(samples),
            "averages": {
                "rtf": self.average(samples, "rtf"),
                "cpu_percent": self.average(samples, "cpu_percent"),
                "rss_mib": self.average(samples, "rss_mib"),
            },
            "gpu_scope": "whole GPU (if NVIDIA SMI available)",
            "measurement_note": "CPU and RSS include ROS launch descendant processes, not the separate Gazebo GUI. "
                                "GPU utilization is device-wide. RTF is computed from Gazebo world stats. "
                                "GUI FPS is not measured.",
            "samples": samples,
        }
        self.result_dir.mkdir(parents=True, exist_ok=True)
        file = self.result_dir / ("mesh_benchmark_" +
                             datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ") + ".json")
        result["run_metadata"] = run_metadata("mesh", "benchmark", file.stem,
                                              outcome="completed",
                                              created_at_utc=result["timestamp_utc"])
        write_result(file, result)
        result["file"] = str(file)
        self.result = result
        self.benchmark = None

