import rclpy
from rclpy.node import Node
from example_interfaces.srv import Trigger
from geometry_msgs.msg import Pose
from moveit_wrapper.motion_planning_interface import Interface
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from moveit_msgs.srv import GetPlanningScene
from moveit_wrapper.planning_scene import PlanningScene

from pathlib import Path


class PickNode(Node):
    def __init__(self):
        super().__init__('pick_node')
        self.cb_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, 'pick', self.pick_callback, callback_group=self.cb_group)

        self.interface = Interface(self)
        self.get_logger().info("PickNode initialized, service /pick ready.")

        self.declare_parameter('scene_file', '')
        self.scene_path = self.get_parameter('scene_file').get_parameter_value().string_value
        self.get_logger().info(f"Using scene file: {self.scene_path}")

        self.get_scene = self.create_client(
            GetPlanningScene,
            'get_planning_scene',
            callback_group=self.cb_group
        )
        while not self.get_scene.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for planning scene service...')

        try:
            self.scene = PlanningScene(self)
            self.get_logger().info("Loading planning scene from YAML...")
            self.scene.load_planning_scene(self.scene_path)
        except Exception as e:
            self.get_logger().error(f"Failed to load file: {e}")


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
        """Execute a pick and place sequence."""
        # Load the planning scene

        # self.scene = await self.get_scene.call_async(
        #     GetPlanningScene.Request())

        # for obj in self.scene.world.collision_objects:
        #     if obj.id == 'object':
        #         self.get_logger().info("Found object to pick.")
        #         break

        # if obj is not None:
        #     first_pose = obj.pose
        #     first_pose.position.z = 0.5

        #     grasp_pose = obj.pose
        #     dz = obj.solid_primitive.dimensions[2]  # increase box height for grasping
        #     grasp_pose.position.z = dz - 0.02

        #     last_pose = Pose()
        #     last_pose.position.x = first_pose.position.x
        #     last_pose.position.y = -first_pose.position.y
        #     last_pose.position.z = grasp_pose.position.z

        first_pose = self.make_pose(0.3, -0.3, 0.5, 1.0, 0.0, 0.0, 0.0)
        grasp_pose = self.make_pose(0.3, -0.3, 0.08, 1.0, 0.0, 0.0, 0.0)
        last_pose = self.make_pose(0.3, 0.3, 0.2, 1.0, 0.0, 0.0, 0.0)

        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_path_pose(first_pose, execute=True)
        await self.interface.open_gripper()
        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_cartesian_path(grasp_pose, execute=True)
        await self.interface.close_gripper()
        self.scene.attach_object('object')
        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_cartesian_path(first_pose, execute=True)
        await self.interface.robot_state.end_effector_pose()
        await self.interface.plan_path_pose(last_pose, execute=True)
        await self.interface.open_gripper()
        self.scene.detach_object('object')

        response.success = True
        response.message = "Pick and place sequence completed"
        # else:
        #     response.success = False
        #     response.message = "Object to pick not found in the scene."
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PickNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
