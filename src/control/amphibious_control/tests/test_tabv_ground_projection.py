import importlib.util
from collections import deque
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from std_msgs.msg import Bool

script = Path(__file__).resolve().parents[1] / 'scripts/tabv_sim_localization.py'
specification = importlib.util.spec_from_file_location('tabv_sim_under_test', script)
module = importlib.util.module_from_spec(specification)
specification.loader.exec_module(module)


class GroundPlaneConstraintTests(unittest.TestCase):
    def setUp(self):
        self.bridge = module.SimulationLocalization.__new__(module.SimulationLocalization)
        self.bridge.lock = threading.RLock()
        self.bridge.ground_plane = True
        self.bridge.frame = 'tabv_ground_sim_origin'
        self.bridge.ground_base_z = 1.0
        self.bridge.mount = np.array([0, 0, .1])
        self.bridge.poses = deque()
        self.bridge.origin = None
        self.bridge.odom_pub = Mock()
        self.bridge.ground_inputs = dict(contact=(Bool(data=True), time.monotonic()),
                                         state=(State(connected=True, armed=False), time.monotonic()))
        self.message = PoseStamped()
        self.message.header.stamp = rospy.Time(10)
        self.message.pose.position.x = 2.0
        self.message.pose.position.z = 3.0
        self.message.pose.orientation.w = 1.0

    def test_ground_projection_preserves_xy_and_uses_contact_plane(self):
        self.bridge.pose(self.message)
        np.testing.assert_allclose(self.bridge.poses[-1][1], [2, 0, 1])
        self.bridge.odom_pub.publish.assert_called_once()

    def test_air_mode_preserves_unconstrained_z(self):
        self.bridge.ground_plane = False
        self.bridge.pose(self.message)
        np.testing.assert_allclose(self.bridge.poses[-1][1], [2, 0, 3])

    def test_armed_state_refuses_ground_projection(self):
        self.bridge.ground_inputs['state'][0].armed = True
        self.bridge.pose(self.message)
        self.bridge.odom_pub.publish.assert_not_called()

    def test_no_contact_refuses_ground_projection(self):
        self.bridge.ground_inputs['contact'][0].data = False
        self.bridge.pose(self.message)
        self.bridge.odom_pub.publish.assert_not_called()

    def test_stale_feedback_refuses_ground_projection(self):
        self.bridge.ground_inputs['contact'] = (Bool(data=True), time.monotonic() - 1)
        self.bridge.pose(self.message)
        self.bridge.odom_pub.publish.assert_not_called()


    def test_shared_truth_preserves_one_origin_across_ground_air_ground(self):
        self.bridge.ground_plane = False
        self.bridge.pose_source = 'gazebo_sim'
        self.bridge.ground_clearance = .1652
        self.message.pose.position.z = .1652
        self.bridge.pose(self.message)
        initial = self.bridge.origin.copy()
        self.message.header.stamp = rospy.Time(11)
        self.message.pose.position.z += 1.1
        self.bridge.pose(self.message)
        airborne = self.bridge.odom_pub.publish.call_args[0][0]
        self.assertAlmostEqual(airborne.pose.pose.position.z, 1.1)
        self.message.header.stamp = rospy.Time(12)
        self.message.pose.position.z = .1652
        self.bridge.pose(self.message)
        np.testing.assert_allclose(self.bridge.origin, initial)
        landed = self.bridge.odom_pub.publish.call_args[0][0]
        self.assertAlmostEqual(landed.pose.pose.position.z, 0)
