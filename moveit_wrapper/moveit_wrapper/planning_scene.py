"""Planning scene module."""

from rclpy.node import Node

from geometry_msgs.msg import Pose

from moveit_msgs.msg import PlanningScene, CollisionObject, AttachedCollisionObject

from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene, LoadGeometryFromFile

from shape_msgs.msg import SolidPrimitive


class PlanningScene:
    """Planning scene class."""

    def __init__(self, node: Node):
        """Init."""
        self.node = node
        self.box_objects = {}
        self.attached_objects = {}

        # clients
        self.get_scene = self.node.create_client(
            GetPlanningScene,
            'get_planning_scene')
        while not self.get_scene.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('get scene service not available yet...')
        self.apply_scene = self.node.create_client(
            ApplyPlanningScene,
            'apply_planning_scene')
        while not self.apply_scene.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('apply scene service not available yet...')
        self.load_scene = self.node.create_client(
            LoadGeometryFromFile,
            'load_geometry_from_file')
        while not self.load_scene.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('load scene service not available yet...')

        # publishers
        self.objects_publisher = self.node.create_publisher(
            CollisionObject,
            'collision_object', 10)
        self.attached_objects_publisher = self.node.create_publisher(
            AttachedCollisionObject,
            'attached_collision_object', 10)

    async def add_box(self, name, pose, dim):
        """Add a box to the planning scene."""
        box_object = CollisionObject()
        box_object.id = name
        box_object.header.frame_id = 'base'
        box_object.id = name

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = dim  # [x, y, z]

        box_object.primitives.append(box)
        box_object.primitive_poses.append(pose)  # geometry_msgs.msg.Pose
        box_object.operation = CollisionObject.ADD

        self.box_objects[name] = box_object  # store the object

        self.objects_publisher.publish(box_object)

    async def remove_box(self, name):
        """Remove box from the planning scene."""
        box_object = self.box_objects.get(name)
        if box_object:
            box_object.operation = CollisionObject.REMOVE
            self.objects_publisher.publish(box_object)
            del self.box_objects[name]

    async def attach_object(self, name):
        """Attach an object to a link."""
        box_object = self.box_objects.get(name)
        if box_object:
            box_object.header.frame_id = 'fer_hand'
            self.objects_publisher.publish(box_object)

    async def detach_object(self, name):
        """Detach an object from a link."""
        box_object = self.box_objects.get(name)
        if box_object:
            box_object.header.frame_id = 'base'
            self.objects_publisher.publish(box_object)

    async def load_planning_scene(self, parameters):
        """Load a planning scene from a file."""
        request = LoadGeometryFromFile.Request()
        file_path = parameters['file_path']

    async def open_gripper(self):
        return await self.planner.set_gripper("open")

    async def close_gripper(self):
        return await self.planner.set_gripper("close")
