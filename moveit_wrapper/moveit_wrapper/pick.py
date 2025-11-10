import rclpy
from rclpy.node import Node
from example_interfaces.srv import Trigger
from geometry_msgs.msg import Pose
from moveit_wrapper.motion_planning_interface import Interface
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

class PickNode(Node):
    def __init__(self):
        super().__init__('pick_node')
        self.cb_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, 'pick', self.pick_callback, callback_group=self.cb_group)

        self.interface = Interface(self)
        self.get_logger().info("PickNode initialized, service /pick ready.")

    def make_pose(self, x, y, z, qx, qy, qz, qw):
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        return pose

    async def pick_callback(self, request, response):
        first_pose = self.make_pose(0.4, 0.3, 0.4, 1.0, 0.0, 0.0, 0.0)
        grasp_pose = self.make_pose(0.4, 0.0, 0.2, 1.0, 0.0, 0.0, 0.0)
        last_pose  = self.make_pose(0.4, -0.3, 0.4, 1.0, 0.0, 0.0, 0.0)

        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_path_pose(first_pose, execute=True)
        await self.interface.open_gripper()
        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_cartesian_path(grasp_pose, execute=True)
        await self.interface.close_gripper()
        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_cartesian_path(first_pose, execute=True)
        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_path_pose(last_pose, execute=True)
        await self.interface.open_gripper()

        response.success = True
        response.message = "Pick and place sequence completed"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PickNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
