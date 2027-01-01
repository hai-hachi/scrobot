"""CI Xacro and control assertions formerly in the Mobility workflow. Run at repo root."""
from pathlib import Path
from xml.etree import ElementTree as ET
for path in ('src/scrobot_description/urdf/scrobot.urdf.xacro',
             'src/scrobot_description/urdf/wheels.xacro',
             'src/scrobot_simulation/urdf/scrobot_sim.urdf.xacro',
             'src/scrobot_simulation/urdf/physics_gazebo.xacro'):
    ET.parse(path)
ui = Path('tools/labs/mobility_lab/index.html').read_text()
for name in ('drive_contact_mu', 'caster_contact_mu', 'wheel_joint_damping',
             'wheel_collision_width', 'drive_slip1', 'drive_slip2',
             'tau_left', 'tau_right', 'leftChart', 'rightChart',
             'matlabFile', 'load-lab-config', 'apply', 'publish'):
    assert name in ui, name
for removed in ('publishStatus', 'labYamlStatus', 'Publish to main simulation'):
    assert removed not in ui, removed
