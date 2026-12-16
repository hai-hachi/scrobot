"""Read-only source/installed calibration inventory, never a publish operation."""
from __future__ import annotations
from pathlib import Path
from .catalog import ROOT
from .profiles import digest

PRODUCTION = {
    'camera': ('scrobot_simulation', 'camera_calibration.yaml'),
    'mobility': ('scrobot_simulation', 'mobility_calibration.yaml'),
    'odometry': ('scrobot_simulation', 'odometry_calibration.yaml'),
    'nav2': ('scrobot_navigation', 'nav2_params.yaml'),
}


def production_status(root: Path = ROOT):
    root = Path(root)
    output = []
    for key, (package, filename) in PRODUCTION.items():
        source = root / 'src' / package / 'config' / filename
        installed = root / 'install' / package / 'share' / package / 'config' / filename
        src = source.read_bytes() if source.is_file() else None
        build = installed.read_bytes() if installed.is_file() else None
        output.append({'key': key, 'source': str(source.relative_to(root)),
                       'installed': str(installed.relative_to(root)),
                       'source_sha256': digest(src), 'installed_sha256': digest(build),
                       'source_exists': src is not None, 'installed_exists': build is not None,
                       'matches_installed': (src == build) if src is not None and build is not None else None,
                       'note': 'Hashes compare source and installed ROS config, not saved Lab YAML. Rebuild/re-source after publication.'})
    return output
