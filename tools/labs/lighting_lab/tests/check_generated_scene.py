"""CI example-world assertions formerly in the Lighting workflow. Run at repo root."""
import sys
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
sys.path.insert(0, "tools/labs/lighting_lab")
from scene import build_world, default_settings
src = Path("src/scrobot_simulation/worlds/badminton_court.sdf")
settings = default_settings()
with tempfile.TemporaryDirectory() as temp:
    target = Path(temp) / "lighting_lab_world.sdf"
    target.write_text(build_world(src, settings))
    world = ET.parse(target).getroot().find("world")
    assert world.get("name") == "badminton_court"
    assert len(world.findall("light")) == 8
    assert sum(light.findtext("cast_shadows") == "true" for light in world.findall("light")) == 2
    camera_models = {
        m.get("name") for m in world.findall("model")
        if m.find("./link/sensor") is not None
    }
    assert camera_models == {
        "lab_overhead_camera", "lab_free_camera"
    }
    assert world.find("./plugin[@filename='gz-sim-user-commands-system']") is not None
    print("Gazebo lighting lab derivative SDF: OK")
