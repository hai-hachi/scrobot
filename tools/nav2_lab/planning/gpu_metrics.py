"""Best-effort host GPU telemetry for the virtual Planner Lab.

NVIDIA uses nvidia-smi, Linux DRM devices use driver-provided sysfs counters.
Unsupported fields remain None. These are whole-device, not process counters.
"""
import csv
import math
from pathlib import Path
import shutil
import subprocess
import time


def numeric(value):
    try:
        value = float(value)
        return value if math.isfinite(value) and value >= 0 else None
    except (TypeError, ValueError):
        return None


def read_text(path):
    try:
        return path.read_text().strip()
    except OSError:
        return None


def nvidia_devices():
    tool = shutil.which("nvidia-smi")
    if not tool:
        return []
    try:
        result = subprocess.run(
            [tool, "--query-gpu=index,name,pci.bus_id,utilization.gpu,memory.used,memory.total",
             "--format=csv,noheader,nounits"],
            capture_output=True, text=True, timeout=1.5, check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return []
    if result.returncode:
        return []
    devices = []
    for row in csv.reader(result.stdout.splitlines(), skipinitialspace=True):
        if len(row) != 6:
            continue
        index, name, bus, util, used, total = (x.strip() for x in row)
        devices.append({
            "name": name or "NVIDIA GPU " + index,
            "pci_bus": bus, "source": "nvidia-smi",
            "utilization_percent": numeric(util),
            "memory_used_mib": numeric(used),
            "memory_total_mib": numeric(total),
        })
    return devices


def drm_devices(root=Path("/sys/class/drm"), nvidia_present=False):
    devices = []
    seen = set()
    vendors = {"0x1002": "AMD", "0x8086": "Intel", "0x10de": "NVIDIA"}
    for card in sorted(Path(root).glob("card[0-9]*")):
        if not card.name[4:].isdigit():
            continue
        dev = card / "device"
        if not dev.exists():
            continue
        real = dev.resolve()
        if real in seen:
            continue
        seen.add(real)
        vendor = read_text(dev / "vendor")
        if vendor == "0x10de" and nvidia_present:
            continue
        util = numeric(read_text(dev / "gpu_busy_percent"))
        used = numeric(read_text(dev / "mem_info_vram_used"))
        total = numeric(read_text(dev / "mem_info_vram_total"))
        name = vendors.get(vendor, "GPU") + " " + card.name
        devices.append({
            "name": name, "pci_bus": real.name, "source": "DRM sysfs",
            "utilization_percent": util,
            "memory_used_mib": None if used is None else used / 1048576,
            "memory_total_mib": None if total is None else total / 1048576,
        })
    return devices


class GPUSampler:
    def __init__(self, interval_s=2.0):
        self.interval_s = interval_s
        self.last = None
        self.cached = None

    def sample(self):
        now = time.monotonic()
        if self.cached is not None and now - self.last < self.interval_s:
            return self.cached
        devices = nvidia_devices()
        devices.extend(drm_devices(nvidia_present=bool(devices)))
        measured = any(d["utilization_percent"] is not None for d in devices)
        note = "Whole-device GPU utilization and VRAM; includes other applications."
        if not measured:
            note += " Utilization unavailable: GPU driver/counters or nvidia-smi not accessible."
        self.cached = {"devices": devices, "available": measured, "note": note}
        self.last = now
        return self.cached
