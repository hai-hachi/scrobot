"""Parse the Xacro XML inputs checked by the former Odometry workflow."""
from xml.etree import ElementTree

for path in ("src/scrobot_simulation/urdf/sensors_gazebo.xacro",
             "src/scrobot_simulation/urdf/scrobot_sim.urdf.xacro"):
    ElementTree.parse(path)
