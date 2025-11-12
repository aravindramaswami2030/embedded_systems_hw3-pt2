"""Node to perform pick and place operations using MoveIt."""

from example_interfaces.srv import Trigger

from geometry_msgs.msg import Pose

from moveit_msgs.srv import GetPlanningScene

from moveit_wrapper.motion_planning_interface import MotionPlanningInterface as Interface

from ament_index_python import get_package_share_directory

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node


class PickNode(Node):
    """Node to perform pick and place operations using MoveIt."""

    def __init__(self):
        """Initialize the PickNode."""
        super().__init__('pick_node')
        self.cb_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, 'pick',
                            self.pick_callback, callback_group=self.cb_group)

        self.interface = Interface(self)
        self.get_logger().info('PickNode initialized, service /pick ready.')

        self.declare_parameter('scene_file', '')
        self.scene_path = self.get_parameter('scene_file').get_parameter_value().string_value
        self.get_logger().info(f'Using scene file: {self.scene_path}')

        self.get_scene = self.create_client(GetPlanningScene,
                                            'get_planning_scene')
        while not self.get_scene.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for planning scene service...')

        self.get_logger().info('Loading planning scene from YAML...')
        self.interface.scene.load_planning_scene(self.scene_path)

    def make_pose(self, x, y, z, qx, qy, qz, qw):
        """Create a Pose message."""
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
        future = await self.get_scene.call_async(
            GetPlanningScene.Request())
        scene = future.scene

        if scene is not None:
            self.get_logger().info('Planning scene retrieved.')

            for obj in scene.world.collision_objects:
                if obj.id == 'object':
                    self.get_logger().info('Found object to pick.')
                    obj_h = obj.primitives[0].dimensions[2]
                    break

            if obj is not None:
                first_pose = Pose()
                first_pose.position.x = obj.pose.position.x
                first_pose.position.y = obj.pose.position.y
                first_pose.position.z = obj_h + 0.1  # above object
                first_pose.orientation.x = 1.0
                first_pose.orientation.y = 0.0
                first_pose.orientation.z = 0.0
                first_pose.orientation.w = 0.0

                grasp_pose = Pose()
                grasp_pose.position.x = obj.pose.position.x
                grasp_pose.position.y = obj.pose.position.y
                grasp_pose.position.z = obj_h - 0.02  # clear gripper
                grasp_pose.orientation.x = 1.0
                grasp_pose.orientation.y = 0.0
                grasp_pose.orientation.z = 0.0
                grasp_pose.orientation.w = 0.0

                prelast_pose = Pose()
                prelast_pose.position.x = first_pose.position.x
                prelast_pose.position.y = -first_pose.position.y
                prelast_pose.position.z = first_pose.position.z
                prelast_pose.orientation = first_pose.orientation

                last_pose = Pose()
                last_pose.position.x = first_pose.position.x
                last_pose.position.y = -first_pose.position.y
                last_pose.position.z = grasp_pose.position.z
                last_pose.orientation.x = 1.0
                last_pose.orientation.y = 0.0
                last_pose.orientation.z = 0.0
                last_pose.orientation.w = 0.0
        else:
            # add parameter retrieval
            first_pose = self.make_pose(0.3, -0.2, 0.5, 1.0, 0.0, 0.0, 0.0)
            grasp_pose = self.make_pose(0.3, -0.2, 0.08, 1.0, 0.0, 0.0, 0.0)
            last_pose = self.make_pose(0.3, 0.3, 0.2, 1.0, 0.0, 0.0, 0.0)

        await self.interface.robot_state.end_effector_pose()
        self.get_logger().info('moving to first pose')
        await self.interface.plan_path_pose(first_pose, execute=True)
        self.get_logger().info('at first pose')
        await self.interface.open_gripper()
        await self.interface.robot_state.end_effector_pose()
        self.get_logger().info('moving to grasp pose')
        await self.interface.plan_cartesian_path(grasp_pose, execute=True)
        self.get_logger().info('at grasp pose')
        self.get_logger().info('attaching object')
        self.interface.scene.attach_object('object')
        self.get_logger().info('object attached')
        await self.interface.close_gripper()

        self.get_logger().info('moving to first pose')
        await self.interface.plan_path_pose(first_pose, execute=True)
        self.get_logger().info('at first pose')

        self.get_logger().info('moving to pre-last pose')
        await self.interface.plan_path_pose(prelast_pose, execute=True)
        self.get_logger().info('at pre-last pose')

        await self.interface.robot_state.end_effector_pose()
        self.get_logger().info('moving to grasp pose')
        await self.interface.plan_path_pose(last_pose, execute=True)
        self.get_logger().info('detaching object')
        await self.interface.open_gripper()
        self.interface.scene.detach_object('object')
        self.get_logger().info('object detached')
        file_path = get_package_share_directory('moveit_wrapper') + '/config/sample_config.yaml'
        response.success = True
        response.message = 'Pick and place sequence completed'
        return response


def main(args=None):
    """Run the main function."""
    rclpy.init(args=args)
    node = PickNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    """Run the main function."""
    main()
