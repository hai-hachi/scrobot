"""Standalone lab inventory; Nav2 pages share one backend."""
from __future__ import annotations
from dataclasses import dataclass

@dataclass(frozen=True)
class Lab:
    key: str
    label: str
    group: str
    port: int
    entrypoint: str
    pages: tuple[tuple[str, str], ...]
    configs: tuple[str, ...]
    summary: str
    resource: str = "gazebo"

LABS = (
    Lab('lighting', 'Lighting', 'World', 8765, 'tools/labs/lighting_lab/server.py',
        (('Scene', '/'), ('Lighting', '/'), ('Rendering', '/')),
        ('lighting',), 'Court illumination, exposure, materials and shadows'),
    Lab('mesh', 'Mesh', 'World', 8771, 'tools/labs/mesh_lab/server.py',
        (('Geometry', '/'), ('Lighting', '/'), ('Benchmark', '/')),
        ('mesh', 'lighting'), 'Visual/collision meshes, TF and rendering'),
    Lab('performance', 'Performance', 'World', 8774, 'tools/labs/performance_lab/server.py',
        (('Overview', '/'), ('Clock', '/'), ('Profiler', '/'), ('Results', '/')),
        ('performance',), 'Full-stack simulated-time synchronization and profiling'),
    Lab('mobility', 'Mobility', 'Robot', 8766, 'tools/labs/mobility_lab/server.py',
        (('Experiment', '/'), ('Calibration', '/'), ('Results', '/')),
        ('mobility',), 'Motor, drivetrain, floor contact and step response'),
    Lab('odometry', 'Odometry', 'Robot', 8767, 'tools/labs/odometry_lab/server.py',
        (('Experiment', '/'), ('Sensors', '/'), ('Analysis', '/')),
        ('odometry', 'mobility'), 'Odometry and fusion validation against ground truth'),
    Lab('camera', 'Camera & AprilTags', 'Perception', 8769, 'tools/labs/camera_lab/server.py',
        (('Camera', '/'), ('AprilTags', '/')),
        ('camera', 'apriltags', 'lighting'), 'D435i mode tuning and tag localization'),
    Lab('yolo', 'YOLO', 'Perception', 8770, 'tools/labs/yolo_lab/server.py',
        (('Camera', '/'), ('Scene', '/'), ('Dataset', '/'), ('Training', '/'), ('Compare', '/')),
        ('yolo', 'camera', 'lighting'), 'Shuttle capture, labeling, training and validation'),
    Lab('nav2', 'Nav2', 'Navigation', 8772, 'tools/labs/nav2_lab/server.py',
        (('Planner', '/'), ('Tracker', '/tracker'), ('Integration', '/integration')),
        ('nav2', 'tracking', 'nav2_integration', 'mobility', 'odometry'),
        'Path planning, SMC/RPP tracking and end-to-end integration'),
    Lab('mission', 'Mission', 'Navigation', 8775, 'tools/labs/mission_lab/server.py',
        (('Setup', '/'), ('Live Run', '/'), ('Results', '/')),
        ('mission',), 'Production-stack localization and autonomous mission acceptance'),
)
BY_KEY = {lab.key: lab for lab in LABS}
GROUPS = ('World', 'Robot', 'Perception', 'Navigation')
