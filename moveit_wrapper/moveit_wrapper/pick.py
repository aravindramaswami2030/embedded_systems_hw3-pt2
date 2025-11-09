import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_wrapper.MotionPlanner import MotionPlanner

class Pick(Node):
    def __init__(self):
        super().__init__('pick')
        self.planner = MotionPlanner(self)
        self.create_timer(2.0, self.run_test)

    async def run_test(self):
        # Example joint goal
        goal_joint = {
            'fer_joint1': 0.0,
            'fer_joint2': -0.5,
            'fer_joint3': 0.3,
            'fer_joint4': -1.0,
            'fer_joint5': 0.0,
            'fer_joint6': 1.2,
            'fer_joint7': 0.0
        }
        result = await self.planner.plan_path_joint(goal_joint, execute=False)
        self.get_logger().info(f"Planner finished with error code: {result.error_code.val}")
        rclpy.shutdown()

def main():
    rclpy.init()
    node = Pick()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
