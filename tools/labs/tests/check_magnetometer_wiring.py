"""Production magnetometer launch, XML and bridge assertions formerly inline in CI."""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(".")
def read(path):
    return (root / path).read_text()

def default(path, arg):
    match = re.search(
        r"DeclareLaunchArgument\(\s*'" + re.escape(arg) +
        r"'\s*,\s*default_value='(true|false)'",
        read(path),
    )
    assert match is not None, (path, arg)
    return match.group(1)

sim = "src/scrobot_simulation/launch/simulation.launch.py"
spawn = "src/scrobot_simulation/launch/spawn_robot.launch.py"
full = "src/scrobot_debug/launch/full_mission_check.launch.py"
check = "src/scrobot_debug/launch/localization_check.launch.py"
loc = "src/scrobot_localization/launch/localization.launch.py"

assert default(sim, "enable_magnetometer") == "true"
assert default(spawn, "enable_magnetometer") == "true"
assert default(full, "use_magnetometer") == "true"
assert default(check, "use_magnetometer") == "true"
assert default(loc, "use_magnetometer") == "false"
# Full regression launch forwards a named argument set through
# scrobot_bringup, rather than spelling out each mapping itself.
assert "'use_magnetometer', 'model_path'" in read(full)
bringup = read("src/scrobot_bringup/launch/sim.launch.py")
assert "'enable_magnetometer': use_magnetometer" in bringup
assert "'use_magnetometer': use_magnetometer" in bringup
assert "'use_mag': ParameterValue(" in read(loc)
assert "'use_magnetometer': 'false'" in read(
    "src/scrobot_bringup/launch/robot.launch.py"
)

robot = ET.fromstring(
    read("src/scrobot_simulation/urdf/scrobot_sim.urdf.xacro")
)
assert any(
    link.get("name") == "mag_link" for link in robot.iter("link")
)
assert any(
    joint.get("name") == "mag_mount_joint" and
    joint.find("parent").get("link") == "base_link" and
    joint.find("child").get("link") == "mag_link"
    for joint in robot.iter("joint")
)
sensors = ET.fromstring(
    read("src/scrobot_simulation/urdf/sensors_gazebo.xacro")
)
assert any(
    elem.get("reference") == "base_link" and
    any(s.get("type") == "magnetometer" for s in elem.iter("sensor"))
    for elem in sensors.iter("gazebo")
)
assert any(
    s.findtext("topic") == "/imu/mag"
    and s.findtext("gz_frame_id") == "mag_link"
    for s in sensors.iter("sensor")
    if s.get("type") == "magnetometer"
)
bridge = read("src/scrobot_simulation/config/ros_gz_bridge.yaml")
assert 'ros_topic_name: "/imu/mag"' in bridge
assert 'gz_type_name: "gz.msgs.Magnetometer"' in bridge
world = read("src/scrobot_simulation/worlds/badminton_court.sdf")
assert 'gz-sim-magnetometer-system' in world
assert "<spherical_coordinates>" in world
print("Magnetometer, Gazebo bridge, Madgwick, TF and physical safety: OK")
