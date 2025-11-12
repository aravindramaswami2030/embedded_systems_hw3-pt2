import unittest
import pytest
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from moveit_wrapper.motion_planning_interface import MotionPlanningInterface
from geometry_msgs.msg import Pose
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import FrontendLaunchDescriptionSource

import rclpy

# Mark the launch description generation as a rostest
# Also, it's called generate_test_description() for a test
# But it still returns a LaunchDescription
@pytest.mark.rostest
def generate_test_description():
    pick_node = Node(
        package='moveit_wrapper',
        executable='pick_node'
    )

    xml_launch = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('moveit_wrapper'),
                'launch',
                'pickplace.launch.xml',
            ])
        ),
        launch_arguments={'use_rviz': 'false'}.items(),
    )

    # Put anything that must be up BEFORE tests run before ReadyToTest()
    return LaunchDescription([
        xml_launch,
        pick_node,
        ReadyToTest(),
    ])

class TestPosition(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        """Runs one time, when the testcase is loaded"""
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        """ Runs one time, when testcase is unloaded"""
        rclpy.shutdown()

    def setUp(self):
        """Runs before every test"""
        # so before every test, we create a new node
        self.node = rclpy.create_node('test_node')
        self.interface = MotionPlanningInterface(self.node)
        rclpy.spin_once(self.node, timeout_sec=1.0)

    def tearDown(self):
        """Runs after every test"""
        # so after every test we destroy the node
        # Is a new node necessary for each test, or could we
        # create the nodes when we setupClass?
        self.node.destroy_node()

    def test_pose_pass(self, launch_service, proc_output, my_argument):
       goal_pose = Pose()
       goal_pose.position.x = 0.4
       goal_pose.position.y = 0.0
       goal_pose.position.z = 0.5
       goal_pose.orientation.x = 1.0
       goal_pose.orientation.y = 0.0
       goal_pose.orientation.z = 0.0
       goal_pose.orientation.w = 0.0

       self.interface.plan_path_pose(goal_pose, execute=True)
       if self.interface.robot_state.end_effector_pose() is not None:
          pose = self.interface.robot_state.end_effector_pose()
          self.node.get_logger().info(f'End effector pose: {pose}')
          result = (abs(pose.position.x - goal_pose.position.x) < 0.01 and
                    abs(pose.position.y - goal_pose.position.y) < 0.01 and
                    abs(pose.position.z - goal_pose.position.z) < 0.01)
       else:
          result = False
        
       #how to verify the pose was achieved help here?
       assert result



       """In UnitTest, any function starting with "test" is run as a test

          Args:
             launch_service - information about the launch
             proc_output - this object streams the output (if any) from the running process
             my_argument - this was passed in when we created the description
       """
       # Here you can use self.node to publish and subscribe
       # launch_testing_ros.WaitForTopics waits for something to be published on a topic
       # spin with rclpy.spin_once()
       # You can check and verify output with proc_output. launch/launch_testing has more information
       # You should specify a timeout for rclpy.spin_once() because if no ROS events happen it will
       # block forever (but if no events happen that is a bug and the test should fail