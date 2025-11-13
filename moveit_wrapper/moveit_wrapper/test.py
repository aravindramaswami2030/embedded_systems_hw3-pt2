"""Test node for MoveIt wrapper functionalities."""

from example_interfaces.srv import Trigger

from geometry_msgs.msg import Pose

from moveit_wrapper.motion_planning_interface import MotionPlanningInterface
from moveit_wrapper.planning_scene import PlanningScene

import rclpy
from rclpy.node import Node


class Test(Node):
    """
    Test node for MoveIt wrapper functionalities.

    SERVICES
    --------
    execute_activity (example_interfaces/srv/Trigger) - Executes
    a planned trajectory

    go_home (example_interfaces/srv/Trigger) - Robot will
    move back to home position

    open_gripper (example_interfaces/srv/Trigger) - Robot will
    open its gripper

    close_gripper (example_interfaces/srv/Trigger) - Robot will
    close its gripper

    plan_pose (example_interfaces/srv/Trigger) - Robot will
    plan a pose based path

    plan_cartesian (example_interfaces/srv/Trigger) - Robot will
    plan a cartesian path

    plan_scene (example_interfaces/srv/Trigger) - Load in
    a scene into the world

    attach_object (example_interfaces/srv/Trigger) - Attach
    collision object

    detach_object (example_interfaces/srv/Trigger) - Detach
    collision object

    """

    def __init__(self):
        """Initialize the Test node."""
        super().__init__('pick')

        # --- Get configuration file path from parameter (set via launch XML)
        self.declare_parameter('config_file', '')
        self.config_path = self.get_parameter('config_file').get_parameter_value().string_value
        self.get_logger().info(f'Using configuration file: {self.config_path}')

        self.declare_parameter('scene_file', '')
        self.scene_path = self.get_parameter('scene_file').get_parameter_value().string_value
        self.get_logger().info(f'Using scene file: {self.scene_path}')

        # --- Initialize MoveIt interface (planner + scene + gripper)
        self.interface = MotionPlanningInterface(self)
        self.planned_result = None

        # --- Create services
        self.create_service(Trigger, 'execute_activity',
                            self.execute_activity_callback)
        self.create_service(Trigger, 'go_home',
                            self.go_home_callback)
        self.create_service(Trigger, 'open_gripper',
                            self.open_gripper_callback)
        self.create_service(Trigger, 'close_gripper',
                            self.close_gripper_callback)
        self.create_service(Trigger, 'plan_pose',
                            self.plan_pose_callback)
        self.create_service(Trigger, 'plan_cartesian',
                            self.plan_cartesian_callback)
        self.create_service(Trigger, 'plan_scene',
                            self.plan_scene_callback)
        self.create_service(Trigger, 'attach_object',
                            self.attach_callback)
        self.create_service(Trigger, 'detach_object',
                            self.detach_callback)

        # --- Plan once on startup (no execution)
        self.timer = self.create_timer(3.0, self.plan_once)

    async def plan_once(self):
        """Plan a joint space path."""
        start_joint = {
            'fer_joint1': 0.0,
            'fer_joint2': -0.785,
            'fer_joint3': 0.0,
            'fer_joint4': -2.356,
            'fer_joint5': 0.0,
            'fer_joint6': 1.571,
            'fer_joint7': 0.785
        }

        goal_joint = {
            'fer_joint1': 0.0,
            'fer_joint2': -0.5,
            'fer_joint3': 0.3,
            'fer_joint4': -1.0,
            'fer_joint5': 0.0,
            'fer_joint6': 1.2,
            'fer_joint7': 0.0
        }

        self.get_logger().info('Planning trajectory (no execution)...')

        self.planned_result = await self.interface.plan_path_joint(
            goal_joint, start_joint=start_joint, execute=False
        )

        if self.planned_result:
            self.get_logger().info('Planning complete. Ready for execution.')
        else:
            self.get_logger().error('Planning failed.')

        self.timer.cancel()

    async def plan_pose_callback(self, request, response):
        """Plans path to a goal pose without execution."""
        goal_pose = Pose()
        goal_pose.position.x = 0.5
        goal_pose.position.y = 0.0
        goal_pose.position.z = 0.4
        goal_pose.orientation.x = 0.0
        goal_pose.orientation.y = 1.0
        goal_pose.orientation.z = 0.0
        goal_pose.orientation.w = 0.0

        self.get_logger().info('Planning to Cartesian pose (no execution)...')
        plan_result = await self.interface.plan_path_pose(
            goal_pose, start_pose=None, execute=True
        )

        if plan_result and plan_result.error_code.val == 1:
            self.get_logger().info('Pose planning successful.')
            response.success = True
            response.message = 'Pose plan successful.'
        else:
            self.get_logger().error('Pose planning failed.')
            response.success = False
            response.message = 'Pose plan failed.'
        return response

    async def plan_cartesian_callback(self, request, response):
        """Plans a Cartesian path between start and goal poses."""
        start_pose = Pose()
        start_pose.position.x = 0.4
        start_pose.position.y = 0.0
        start_pose.position.z = 0.4
        start_pose.orientation.x = 0.0
        start_pose.orientation.y = 1.0
        start_pose.orientation.z = 0.0
        start_pose.orientation.w = 0.0

        goal_pose = Pose()
        goal_pose.position.x = 0.6
        goal_pose.position.y = 0.0
        goal_pose.position.z = 0.3
        goal_pose.orientation.x = 0.0
        goal_pose.orientation.y = 1.0
        goal_pose.orientation.z = 0.0
        goal_pose.orientation.w = 0.0

        self.get_logger().info('Planning Cartesian path...')
        plan_result = await self.interface.plan_cartesian_path(
            goal_pose=goal_pose, start_pose=start_pose, execute=True
        )

        if plan_result and getattr(plan_result, 'fraction', 0.0) > 0.7:
            response.success = True
            response.message = f'Cartesian plan successful with fraction \
                            {plan_result.fraction:.2f}'

            self.get_logger().info(response.message)
        else:
            response.success = False
            response.message = 'Cartesian path planning failed or incomplete.'
            self.get_logger().error(response.message)
        return response

    async def execute_activity_callback(self, request, response):
        """Execute the planned trajectory."""
        if not self.planned_result:
            response.success = False
            response.message = 'No trajectory planned yet.'
            return response

        exec_result = await self.interface.execute_trajectory(
            self.planned_result.planned_trajectory
        )
        response.success = True
        response.message = f'Execution finished with code: {exec_result.error_code.val}'
        return response

    async def go_home_callback(self, request, response):
        """Move the robot to the home position."""
        try:
            self.get_logger().info(
                f'Moving to home position using YAML: {self.config_path}, key: named_config_1'
            )

            result = await self.interface.plan_path_named_pose(
                configuration_name='named_config_1',
                configuration_path=self.config_path,
                start_pose=None,
                execute=True
            )

            response.success = True
            response.message = f'Returned to home, error code: {result.error_code.val}'
        except Exception as e:
            self.get_logger().error(f'Failed to go home: {e}')
            response.success = False
            response.message = f'Error: {e}'
        return response

    async def open_gripper_callback(self, request, response):
        """Open the gripper."""
        self.get_logger().info('Opening gripper...')
        result = await self.interface.open_gripper()
        response.success = True
        response.message = f'Gripper opened, error code: {result.error_code.val}'
        return response

    async def close_gripper_callback(self, request, response):
        """Close the gripper."""
        self.get_logger().info('Closing gripper...')
        result = await self.interface.close_gripper()
        response.success = True
        response.message = f'Gripper closed, error code: {result.error_code.val}'
        return response

    def plan_scene_callback(self, request, response):
        """Plan the scene."""
        self.scene = PlanningScene(self)
        self.get_logger().info('Loading planning scene from YAML...')
        self.scene.load_planning_scene(self.scene_path)
        response.success = True
        response.message = 'Planning scene loaded successfully.'
        return response

    def attach_callback(self, request, response):
        """Attach an object to the robot."""
        self.get_logger().info('Attaching object to the robot...')
        self.scene.attach_object('object')
        response.success = True
        response.message = 'Object "object" attached successfully.'
        return response

    def detach_callback(self, request, response):
        """Detach an object from the robot."""
        self.get_logger().info('Detaching object from the robot...')
        self.scene.detach_object('object')
        response.success = True
        response.message = 'Object "object" detached successfully.'
        return response


def main():
    """Run the main function."""
    rclpy.init()
    node = Test()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    """Run the main function."""
    main()
