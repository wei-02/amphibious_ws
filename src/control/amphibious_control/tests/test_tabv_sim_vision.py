import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from nav_msgs.msg import Odometry

script = Path(__file__).resolve().parents[1] / 'scripts/tabv_sim_vision.py'
specification = importlib.util.spec_from_file_location('tabv_vision_under_test', script)
module = importlib.util.module_from_spec(specification)
specification.loader.exec_module(module)


class SimulationVisionTests(unittest.TestCase):
    def setUp(self):
        self.bridge = module.SimulationVision.__new__(module.SimulationVision)
        self.bridge.mount = np.array([.1, .0, .1])
        self.bridge.publisher = Mock()
        self.bridge.last_stamp = None
        self.message = Odometry()
        self.message.header.stamp = rospy.Time(10)
        self.message.header.frame_id = 'tabv_sim_world'
        self.message.pose.pose.position.x = 2.1
        self.message.pose.pose.position.z = 1.1
        self.message.pose.pose.orientation.w = 1.0

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(10))
    def test_base_pose_not_lidar_pose_and_preserves_height(self, now):
        self.bridge.receive(self.message)
        output = self.bridge.publisher.publish.call_args[0][0]
        self.assertAlmostEqual(output.pose.position.x, 2.0)
        self.assertAlmostEqual(output.pose.position.z, 1.1)
        self.assertEqual(output.header.frame_id, 'tabv_map')
        self.assertEqual(output.header.stamp, self.message.header.stamp)

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(11))
    def test_stale_data_is_not_republished_as_new_vision(self, now):
        self.bridge.receive(self.message)
        self.bridge.publisher.publish.assert_not_called()

    @patch.object(rospy.Time, 'now', return_value=rospy.Time(10))
    def test_invalid_frame_or_quaternion_rejected(self, now):
        self.message.header.frame_id = 'camera_init'
        self.bridge.receive(self.message)
        self.message.header.frame_id = 'tabv_sim_world'
        self.message.pose.pose.orientation.w = 0.0
        self.bridge.receive(self.message)
        self.bridge.publisher.publish.assert_not_called()
