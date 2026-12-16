"""Offline GPU sampler regressions."""
from pathlib import Path
import sys
from types import SimpleNamespace
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import gpu_metrics as g


def test_nvidia_devices_and_missing_fields(monkeypatch):
    monkeypatch.setattr(g.shutil,"which",lambda _: "/usr/bin/nvidia-smi")
    monkeypatch.setattr(g.subprocess,"run",lambda *args,**kwargs: SimpleNamespace(
        returncode=0,stdout="0, RTX A, 0000:01:00.0, 37, 1024, 8192\n1, RTX B, 0000:02:00.0, N/A, N/A, 4096\n"))
    first,second=g.nvidia_devices()
    assert first["utilization_percent"]==37
    assert first["memory_used_mib"]==1024
    assert second["utilization_percent"] is None
    assert second["memory_used_mib"] is None


def test_drm_vram_and_nvidia_dedup(tmp_path):
    dev=tmp_path/"card0/device"
    dev.mkdir(parents=True)
    (dev/"vendor").write_text("0x1002")
    (dev/"gpu_busy_percent").write_text("15")
    (dev/"mem_info_vram_used").write_text(str(512*1048576))
    (dev/"mem_info_vram_total").write_text(str(4096*1048576))
    nvidia=tmp_path/"card1/device"
    nvidia.mkdir(parents=True)
    (nvidia/"vendor").write_text("0x10de")
    devices=g.drm_devices(tmp_path,nvidia_present=True)
    assert len(devices)==1
    assert devices[0]["utilization_percent"]==15
    assert devices[0]["memory_used_mib"]==512
    assert devices[0]["memory_total_mib"]==4096


def test_missing_gpu_is_not_zero(monkeypatch):
    monkeypatch.setattr(g,"nvidia_devices",lambda: [])
    monkeypatch.setattr(g,"drm_devices",lambda **kwargs: [])
    value=g.GPUSampler().sample()
    assert not value["available"]
    assert value["devices"]==[]
