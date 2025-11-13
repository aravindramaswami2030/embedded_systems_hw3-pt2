import unittest
import pytest
from launch import LaunchDescription
from launch_testing.actions import ReadyToTest
from moveit_wrapper.motion_planning_interface import MotionPlanningInterface
from geometry_msgs.msg import Pose
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from time import sleep

import asyncio
import rclpy

from moveit_msgs.msg import MoveItErrorCodes

# Mark the launch description generation as a rostest
# Also, it's called generate_test_description() for a test
# But it still returns a LaunchDescription
@pytest.mark.rostest
def generate_test_description():
    """Launch the Franka demo (headless) for integration tests."""

    franka_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('franka_fer_moveit_config'),
                'launch/',
                'demo.launch.py',
            ])
        ),
        launch_arguments={
            'use_rviz': 'false',
        }.items(),
    )
    return LaunchDescription([
        franka_demo,
        ReadyToTest(),
    ])

class TestPosition(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        """Runs one time, when the testcase is loaded"""
        rclpy.init()
        cls._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(cls._loop)

    @classmethod
    def tearDownClass(cls):
        """ Runs one time, when testcase is unloaded"""
        rclpy.shutdown()

    def setUp(self):
        """Initialize the test."""
        sleep(10)
        self.node = rclpy.create_node('test_node')
        self.mpi = MotionPlanningInterface(self.node)

        while (self.mpi.robot_state.current_joint_state is None):
            rclpy.spin_once(self.node)

    def tearDown(self):
        """Runs after every test"""
        self.node.destroy_node()

    def _await(self, coro):
        """Run a coroutine using the ROS global executor and return its result."""
        ex = rclpy.get_global_executor()
        future = ex.create_task(coro)
        rclpy.spin_until_future_complete(self.node, future, executor=ex)
        return future.result()

    def test_pose_achieved(self):
        """Test that the pose is achieved."""
        object_pose = Pose()
        object_pose.position.x = 0.4
        object_pose.position.y = 0.0
        object_pose.position.z = 0.5
        object_pose.orientation.x = 1.0
        object_pose.orientation.y = 0.0
        object_pose.orientation.z = 0.0
        object_pose.orientation.w = 0.0

        result = self._await(self.mpi.plan_path_pose(goal_pose=object_pose))

        assert result.error_code.val == MoveItErrorCodes.SUCCESS, (
            f"Planning failed with error code {result.error_code.val}"
        )