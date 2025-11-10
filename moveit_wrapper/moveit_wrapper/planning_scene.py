"""Planning scene module."""

from rclpy.node import Node

from geometry_msgs.msg import Pose

from moveit_msgs.msg import CollisionObject, AttachedCollisionObject

from shape_msgs.msg import SolidPrimitive


class PlanningScene:
    """Planning scene class."""

    def __init__(self, node: Node):
        """Init."""
        self.node = node
        self.objects = {}
        self.attached_objects = {}

        # load boxes from parameters
        self.boxes = self.node.get_parameter('boxes').value

        # publishers
        self.objects_publisher = self.node.create_publisher(
            CollisionObject,
            'collision_object', 10)
        self.attached_objects_publisher = self.node.create_publisher(
            AttachedCollisionObject,
            'attached_collision_object', 10)

    def add_box(self, name, pose, dimensions):
        """Add a box to the planning scene."""
        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = dimensions
        # box.pose = pose

        new_co = CollisionObject()
        new_co.id = name
        new_co.header.frame_id = 'base'
        new_co.primitives.append(box)
        new_co.primitive_poses.append(pose)
        new_co.operation = CollisionObject.ADD
        self.objects_publisher.publish(new_co)

        # update dict
        self.objects[name] = new_co

    def remove_box(self, name):
        """Remove box from the planning scene."""
        remove_co = CollisionObject()
        remove_co.id = name
        remove_co.operation = CollisionObject.REMOVE
        self.objects_publisher.publish(remove_co)

        # update dict
        del self.objects[name]

    def attach_object(self, name):
        """Attach an object to a link."""
        box_object = self.objects[name]

        # add to AttachedCollisionObject
        attached_object = AttachedCollisionObject()
        attached_object.link_name = 'fer_hand'
        attached_object.object = box_object
        attached_object.object.operation = CollisionObject.ADD

        # remove from CollisionObject
        removed_object = CollisionObject()
        removed_object.id = name
        removed_object.operation = CollisionObject.REMOVE

        # publish
        self.attached_objects_publisher.publish(attached_object)
        self.objects_publisher.publish(removed_object)

        # update dicts
        self.attached_objects[name] = attached_object
        del self.objects[name]

    def detach_object(self, name):
        """Detach an object from a link."""
        attached_object = self.attached_objects[name]

        # add to CollisionObject
        box_object = attached_object.object
        box_object.operation = CollisionObject.ADD

        # remove from AttachedCollisionObject
        removed_object = AttachedCollisionObject()
        removed_object.object.id = name
        removed_object.object.operation = CollisionObject.REMOVE

        # publish
        self.objects_publisher.publish(box_object)
        self.attached_objects_publisher.publish(removed_object)

        # update dicts
        self.objects[name] = box_object
        del self.attached_objects[name]

    def load_planning_scene(self):
        """Load a planning scene from a yaml file."""
        for box in self.boxes:
            name = box['name']
            pose_ = box['pose']
            pose = Pose()
            pose.position.x = pose_['position']['x']
            pose.position.y = pose_['position']['y']
            pose.position.z = pose_['position']['z']
            pose.orientation.x = pose_['orientation']['x']
            pose.orientation.y = pose_['orientation']['y']
            pose.orientation.z = pose_['orientation']['z']
            pose.orientation.w = pose_['orientation']['w']
            dim_ = box['dimensions']
            dimensions = [dim_['x'], dim_['y'], dim_['z']]
            self.add_box(name, pose, dimensions)