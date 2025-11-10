"""Planning scene module."""

from rclpy.node import Node

from geometry_msgs.msg import Pose

from moveit_msgs.msg import CollisionObject, AttachedCollisionObject

from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene, LoadGeometryFromFile

from shape_msgs.msg import SolidPrimitive


class PlanningScene:
    """Planning scene class."""

    def __init__(self, node: Node):
        """Init."""
        self.node = node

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
        # self.objects_publisher = self.node.create_publisher(
        #     CollisionObject,
        #     'collision_object', 10)
        # self.attached_objects_publisher = self.node.create_publisher(
        #     AttachedCollisionObject,
        #     'attached_collision_object', 10)

    async def apply_scene_(self, scene):
        """Apply a planning scene."""
        request = ApplyPlanningScene.Request(scene=scene)
        future = self.apply_scene.call_async(request)
        return await future

    def make_box(self, name: str, pose: Pose, dims_xyz):
        """Make a box collision object."""
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = list(dims_xyz)
        # box.pose = pose

        co = CollisionObject()
        co.id = name
        co.header.frame_id = 'base'
        co.primitives.append(box)
        co.primitive_poses.append(pose)
        return co

    async def add_box(self, name, pose, dims_xyz):
        """Add a box to the planning scene."""
        self.scene_response = await self.get_scene.call_async(
            GetPlanningScene.Request())

        co = self.make_box(name, pose, dims_xyz)
        co.operation = CollisionObject.ADD

        self.scene_response.scene.world.collision_objects.append(co)
        response = await self.apply_scene_(self.scene_response.scene)
        return response

    async def remove_box(self, name):
        """Remove box from the planning scene."""
        self.scene_response = await self.get_scene.call_async(
            GetPlanningScene.Request())

        box_object = CollisionObject()
        box_object.id = name
        box_object.operation = CollisionObject.REMOVE

        self.scene_response.scene.world.collision_objects.remove(box_object)

        response = await self.apply_scene_(self.scene_response.scene)
        return response

    async def attach_object(self, name):
        """Attach an object to a link."""
        self.scene_response = await self.get_scene.call_async(
            GetPlanningScene.Request())

        for box_object in self.scene_response.scene.world.collision_objects:
            if box_object.id == name:
                break

        # add to AttachedCollisionObject
        attached_object = AttachedCollisionObject()
        attached_object.link_name = 'fer_hand'
        attached_object.object = box_object
        attached_object.object.operation = CollisionObject.ADD

        # remove from CollisionObject
        removed_object = CollisionObject()
        removed_object.id = name
        removed_object.operation = CollisionObject.REMOVE

        self.scene_response.scene.robot_state.attached_collision_objects.append(attached_object)
        self.scene_response.scene.world.collision_objects.remove(removed_object)

        response = await self.apply_scene_(self.scene_response.scene)
        return response

    async def detach_object(self, name):
        """Detach an object from a link."""
        self.scene_response = await self.get_scene.call_async(
            GetPlanningScene.Request())

        for attached_object in self.scene_response.scene.robot_state.attached_collision_objects:
            if attached_object.object.id == name:
                break

        # add to CollisionObject
        box_object = attached_object.object
        box_object.operation = CollisionObject.ADD

        # remove from AttachedCollisionObject
        removed_object = AttachedCollisionObject()
        removed_object.object.id = name
        removed_object.object.operation = CollisionObject.REMOVE

        self.scene_response.scene.world.collision_objects.append(box_object)
        self.scene_response.scene.robot_state.attached_collision_objects.remove(removed_object)
        response = await self.apply_scene_(self.scene_response.scene)
        return response


    async def load_planning_scene(self, filepath):
        """Load a planning scene from a .scene file."""
        request = LoadGeometryFromFile.Request()
        response = await self.load_scene.call_async(request)
        return response