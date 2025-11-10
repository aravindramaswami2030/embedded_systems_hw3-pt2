import rclpy
from rclpy.node import Node
from example_interfaces.srv import Trigger
from pathlib import Path
from moveit_wrapper.motion_planning_interface import Interface


class Pick(Node):
    def __init__(self):
        super().__init__('pick')

        # --- Get configuration file path from parameter (set via launch XML)
        self.declare_parameter('config_file', str(Path.home() / 'sample_config.yaml'))
        self.config_path = self.get_parameter('config_file').get_parameter_value().string_value
        self.get_logger().info(f"Using configuration file: {self.config_path}")

        # --- Initialize MoveIt interface (planner + scene + gripper)
        self.interface = Interface(self)
        self.planned_result = None

        # --- Create services
        self.create_service(Trigger, 'execute_activity', self.execute_activity_callback)
        self.create_service(Trigger, 'go_home', self.go_home_callback)
        self.create_service(Trigger, 'open_gripper', self.open_gripper_callback)
        self.create_service(Trigger, 'close_gripper', self.close_gripper_callback)

        # --- Plan once on startup (no execution)
        self.timer = self.create_timer(3.0, self.plan_once)

    async def plan_once(self):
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

        self.get_logger().info("Planning trajectory (no execution)...")

        # Use interface directly
        self.planned_result = await self.interface.plan_path_joint(
            goal_joint, start_joint=start_joint, execute=False
        )

        if self.planned_result:
            self.get_logger().info("Planning complete. Ready for execution service call.")
        else:
            self.get_logger().error("Planning failed.")

        self.timer.cancel()

    async def execute_activity_callback(self, request, response):
        if not self.planned_result:
            response.success = False
            response.message = "No trajectory planned yet."
            return response

        exec_result = await self.interface.execute_trajectory(
            self.planned_result.planned_trajectory
        )
        response.success = True
        response.message = f"Execution finished with code: {exec_result.error_code.val}"
        return response

    async def go_home_callback(self, request, response):
        try:
            self.get_logger().info(
                f"Moving to home position using YAML: {self.config_path}, key: named_config_1"
            )

            result = await self.interface.plan_path_named_pose(
                configuration_name='named_config_1',
                configuration_path=self.config_path,
                start_pose=None,
                execute=True
            )

            response.success = True
            response.message = f"Returned to home, error code: {result.error_code.val}"
        except Exception as e:
            self.get_logger().error(f"Failed to go home: {e}")
            response.success = False
            response.message = f"Error: {e}"
        return response
    
    async def open_gripper_callback(self, request, response):
        self.get_logger().info("Opening gripper...")
        result = await self.interface.open_gripper()
        response.success = True
        response.message = f"Gripper opened, error code: {result.error_code.val}"
        return response

    async def close_gripper_callback(self, request, response):
        self.get_logger().info("Closing gripper...")
        result = await self.interface.close_gripper()
        response.success = True
        response.message = f"Gripper closed, error code: {result.error_code.val}"
        return response

   


def main():
    rclpy.init()
    node = Pick()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
