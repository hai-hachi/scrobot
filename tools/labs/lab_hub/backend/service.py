"""Hub composition: process ownership, profiles, runs and workspace status."""
from pathlib import Path
import os
from tools.labs.lab_hub.catalog import BY_KEY
from tools.labs.lab_hub.profiles import Profiles
from tools.labs.lab_hub.runs import Runs
from tools.labs.lab_hub.runtime import Runtime
from tools.labs.lab_hub.speed import get as get_speed

ROOT = Path(__file__).resolve().parents[4]


class Hub:
    def __init__(self, root: Path = ROOT):
        self.root = Path(root)
        self.results = self.root / 'evaluation_results/lab_hub'
        self.runtime = Runtime(self.results / 'logs')
        self.profiles = Profiles(root=self.root, results=self.results)
        self.runs = Runs(root=self.root)

    def status(self):
        status = self.runtime.status()
        status['speed'] = {lab: get_speed(lab) for lab in BY_KEY}
        status['workspace'] = {'ros_sourced': bool(os.getenv('AMENT_PREFIX_PATH')),
                               'ros_domain_id': os.getenv('ROS_DOMAIN_ID', 'default'),
                               'gazebo_partition': os.getenv('GZ_PARTITION', 'default')}
        return status


