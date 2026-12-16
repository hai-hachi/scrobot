"""Integration collision telemetry without ROS/Gazebo runtime dependency."""
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from integration.collisions import CollisionMonitor, contacted_fixtures
from integration.runtime import (world_with_wrench,
                                 configure_rpp_collision_prediction)


def contact(a,b):
    return NS(collision1=NS(name=a),collision2=NS(name=b))


class CollisionMonitorTests(unittest.TestCase):
    def test_filter_robot_fixture_only_and_both_orientations(self):
        box="nav2_lab_box_001::fixture::body_collision"
        human="nav2_lab_human_002::fixture::body_collision"
        robot="scrobot::base_link::base_collision"
        hits=contacted_fixtures([
            contact(box,"ground_plane::link::collision"),
            contact(robot,"ground_plane::link::collision"),
            contact(box,robot),
            contact(robot,human),
            contact(box,human),
        ])
        self.assertEqual(hits,["nav2_lab_box_001","nav2_lab_human_002"])

    def test_contact_episode_not_every_sensor_sample(self):
        box="nav2_lab_box_001::fixture::body_collision"
        robot="scrobot::base_link::base_collision"
        monitor=CollisionMonitor(1,episode_gap_s=.25)
        self.assertFalse(monitor.summary()["collision_monitor_available"])
        self.assertEqual(monitor.add([],10.,None,9.),[])
        first=monitor.add([contact(box,robot)],10.1,{"x":1.2,"y":-2.},9.)
        self.assertEqual(len(first),1)
        self.assertEqual(first[0]["t"],1.1)
        self.assertEqual(first[0]["obstacle"],"nav2_lab_box_001")
        monitor.add([contact(box,robot)],10.2,{"x":1.2,"y":-2.},9.)
        monitor.add([],10.3,None,9.)
        monitor.add([contact(box,robot)],10.5,None,9.)
        summary=monitor.summary()
        self.assertTrue(summary["collision_detected"])
        self.assertEqual(summary["collision_count"],2)
        self.assertEqual(summary["collision_monitor_samples"],5)

    def test_verified_empty_and_unverified_obstacle(self):
        empty=CollisionMonitor(0)
        self.assertEqual(empty.summary()["collision_count"],0)
        unknown=CollisionMonitor(2)
        self.assertIsNone(unknown.summary()["collision_count"])
        self.assertFalse(unknown.summary()["collision_monitor_available"])
        unknown.add([],1.)
        self.assertEqual(unknown.summary()["collision_count"],0)

    def test_world_contact_sensors_are_integration_only_and_idempotent(self):
        sample="""<sdf version="1.9"><world name="badminton_court">
            <model name="nav2_lab_box_001"><static>true</static>
              <link name="fixture"><collision name="body_collision"/></link>
            </model>
            <model name="other"><link name="fixture"/></model>
        </world></sdf>"""
        with tempfile.TemporaryDirectory() as temp:
            world=Path(temp)/"world.sdf"
            world.write_text(sample)
            world_with_wrench(world)
            world_with_wrench(world)
            root=ET.parse(world).getroot()
            model=root.find("./world/model[@name='nav2_lab_box_001']")
            sensor=model.find("./link/sensor[@name='fixture_contact']")
            self.assertIsNotNone(sensor)
            self.assertEqual(sensor.findtext("topic"),"/nav2_lab/integration/contacts")
            self.assertEqual(sensor.findtext("contact/collision"),"body_collision")
            self.assertIsNone(root.find("./world/model[@name='other']/link/sensor"))
            plugins=root.findall("./world/plugin")
            self.assertEqual(sum(x.get("name")=="gz::sim::systems::Contact"
                                 for x in plugins),1)

    def test_rpp_off_only_does_not_change_smc(self):
        cfg={"controller_server":{"ros__parameters":{
            "RPP":{"use_collision_detection":True,"desired_linear_vel":.4},
            "SMC_EY_2ND":{"heading_initial_enabled":True}}}}
        configure_rpp_collision_prediction(cfg,False)
        values=cfg["controller_server"]["ros__parameters"]
        self.assertFalse(values["RPP"]["use_collision_detection"])
        self.assertEqual(values["RPP"]["desired_linear_vel"],.4)
        self.assertEqual(values["SMC_EY_2ND"],{"heading_initial_enabled":True})
        configure_rpp_collision_prediction(cfg,True)
        self.assertTrue(values["RPP"]["use_collision_detection"])


if __name__=="__main__":
    unittest.main()
