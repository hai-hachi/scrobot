"""Cross-lab RTF caps are world-only and leave simulated Hz unchanged."""
from pathlib import Path
from xml.etree import ElementTree as ET
import pytest

from tools.labs.shared import sim_speed
from tools.labs.shared.sync_lab_theme import layout_block


def test_speed_setting_is_lab_specific_atomic_and_validated(tmp_path, monkeypatch):
    monkeypatch.setattr(sim_speed, "FILE", tmp_path / "simulation_speed.yaml")
    assert sim_speed.get("camera") == 0.25
    assert sim_speed.get("nav2") == 0.25
    assert sim_speed.save("camera", 0.25) == 0.25
    assert sim_speed.save("nav2", 0.5) == 0.5
    assert sim_speed.get("camera") == 0.25
    assert sim_speed.get("nav2") == 0.5
    for invalid in (0, -0.1, 1.1, float("nan"), True, "0.25"):
        with pytest.raises(ValueError):
            sim_speed.save("camera", invalid)
    assert sim_speed.get("camera") == 0.25


def test_nav2_planner_and_tracker_share_one_rtf_without_touching_other_labs(
        tmp_path, monkeypatch):
    file = tmp_path / "simulation_speed.yaml"
    monkeypatch.setattr(sim_speed, "FILE", file)
    assert sim_speed.get("nav2") == sim_speed.get("tracking") == 0.25
    sim_speed.save("camera", .80)
    sim_speed.save("tracking", .40)
    assert sim_speed.get("nav2") == sim_speed.get("tracking") == .40
    sim_speed.save("nav2", .25)
    assert sim_speed.read_all()["nav2"] == .25
    assert sim_speed.read_all()["tracking"] == .25
    assert sim_speed.get("camera") == .80

    # Handle older saves that used two different tab keys. Planner wins
    # deterministically and the next save reconciles their file entries.
    file.write_text(
        "schema_version: 1\nlab: simulation_speed\nsettings:\n"
        "  nav2: 0.35\n  tracking: 0.70\n  camera: 0.80\n")
    assert sim_speed.get("tracking") == sim_speed.get("nav2") == .35
    sim_speed.save("mobility", .65)
    assert sim_speed.read_all()["tracking"] == .35
    assert sim_speed.read_all()["nav2"] == .35
    assert sim_speed.get("camera") == .80
    assert sim_speed.get("mobility") == .65

    file.write_text(
        "schema_version: 1\nlab: simulation_speed\nsettings:\n"
        "  tracking: 0.45\n")
    assert sim_speed.get("nav2") == sim_speed.get("tracking") == .45


def test_world_speed_copy_preserves_original_physics_and_sensor_rates(tmp_path):
    source = tmp_path / "source.sdf"
    destination = tmp_path / "capped.sdf"
    original = (
        '<sdf version="1.10"><world name="x"><physics>'
        '<max_step_size>0.001</max_step_size>'
        '<real_time_factor>1.0</real_time_factor></physics>'
        '<model name="a"><link name="b">'
        '<sensor name="c" type="camera"><update_rate>30</update_rate>'
        '</sensor></link></model></world></sdf>'
    )
    source.write_text(original)
    sim_speed.cap_world(source, destination, 0.25)
    assert source.read_text() == original
    world = ET.parse(destination).getroot().find("world")
    assert world.findtext("physics/real_time_factor") == "0.25"
    assert world.findtext("physics/max_step_size") == "0.001"
    assert world.findtext(".//sensor/update_rate") == "30"
    sim_speed.cap_world(destination, destination, .5)
    assert ET.parse(destination).getroot().findtext("world/physics/real_time_factor") == "0.5"


def test_malformed_world_and_invalid_rtf_fail_without_overwrite(tmp_path):
    source = tmp_path / "original.sdf"
    destination = tmp_path / "generated.sdf"
    source.write_text('<sdf version="1.10"><world name="x"/></sdf>')
    destination.write_text("do not overwrite")
    with pytest.raises(ValueError):
        sim_speed.cap_world(source, destination, 0.25)
    assert destination.read_text() == "do not overwrite"
    with pytest.raises(ValueError):
        sim_speed.cap_world(source, destination, 4.0)
    assert destination.read_text() == "do not overwrite"


def test_all_previously_existing_lab_dashboards_have_speed_cap_and_backend():
    root = Path(__file__).resolve().parents[4]
    paths = {
        "lighting": ("lighting_lab", "server.py", "index.html"),
        "mobility": ("mobility_lab", "server.py", "index.html"),
        "odometry": ("odometry_lab", "server.py", "index.html"),
        "camera": ("camera_lab", "server.py", "index.html"),
        "yolo": ("yolo_lab", "server.py", "index.html"),
        "mesh": ("mesh_lab", "server.py", "index.html"),
        "nav2": ("nav2_lab/planning", "web_server.py", "web/index.html"),
    }
    for lab, (folder, backend, html) in paths.items():
        api = (root / "tools" / "labs" / folder / backend).read_text()
        transport = "backend/http_api.py" if lab in {"mesh", "yolo"} else "http_api.py"
        api += (root / "tools" / "labs" / folder / transport).read_text()
        if lab in {"mesh", "lighting", "mobility", "odometry", "camera", "yolo", "nav2"}:
            api += (root / "tools" / "labs" / folder / "backend/runtime.py").read_text()
        browser = (root / "tools" / "labs" / folder / html).read_text()
        assert '"/api/sim-speed"' in api, lab
        assert "read_speed" in api and "save_speed" in api, lab
        assert "cap_world" in api, lab
        if lab == "nav2":
            # Planner and Tracker now load one JS control; do not duplicate
            # their slider logic as two separate inline HTML snippets.
            tracker_html = (root / "tools/labs/nav2_lab/tracking/web/index.html").read_text()
            shared = (root / "tools/labs/nav2_lab/shared/rtf_control.js").read_text()
            assert 'src="/lab-rtf.js"' in browser
            assert 'src="/lab-rtf.js"' in tracker_html
            assert 'id="lab-rtf-slider"' in shared
            assert "30 simulated Hz" in shared and "100 simulated Hz" in shared
            assert "(30 * requested).toFixed(2)" in shared
            assert "(100 * requested).toFixed(2)" in shared
            assert "wall Hz" in shared
        else:
            assert 'id="lab-rtf-slider"' in browser, lab
            assert "30 simulated Hz" in browser and "100 simulated Hz" in browser, lab
            # Verify the canonical layout adapter before excluding it.
            layout = layout_block(lab)
            assert browser.count(layout) == 1, lab
            application = browser.replace(layout, "")
            # Each standalone page has two native scripts and the shared
            # components script after the layout adapter is removed.
            assert application.count("<script>") == 2, lab
            assert application.count("</script>") == application.count("<script"), lab
            assert application.count('id="scrobot-components"') == 1, lab


def test_frequency_labels_are_both_domains_not_scaled_targets():
    root = Path(__file__).resolve().parents[4]
    nav = (root / "tools/labs/nav2_lab/planning/web/index.html").read_text()
    odom = (root / "tools/labs/odometry_lab/index.html").read_text()
    light = (root / "tools/labs/lighting_lab/backend/runtime.py").read_text()
    assert "<th>Wall Hz</th><th>Sim Hz</th>" in nav
    assert "<th>Measured sim Hz</th><th>Wall Hz</th>" in odom
    assert '"wall_fps"' in light and '"sim_fps"' in light
