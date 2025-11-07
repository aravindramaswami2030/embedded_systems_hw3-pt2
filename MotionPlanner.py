"""Motion Planner Class."""
from typing import Optional

from geometry_msgs.msg import Pose, Vector3

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, RobotState, WorkspaceParameters

from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node

from sensor_msgs.msg import JointState



class MotionPlanner():
    """Motion Planner class."""

    def __init__(self, node: Node):
        self.node = node
        self.plan_client = ActionClient(self.node, MoveGroup, 'move_action')
        if not self.plan_client.wait_for_server(timeout_sec=10):
            raise RuntimeException("move_action action server not ready")
    
    # Methods to plan various paths

    async def plan_path_joint(self,  goal_joint: dict[str, float],
                              start_joint: Optional[dict[str, float]] = None,
                              save: bool = True,
                              execute: bool = False):
        
        motion_plan_request = MotionPlanRequest()
        # construct the workspace
        motion_plan_request.workspace_parameters = WorkspaceParameters(
            frame_id='base',
            min_corner=Vector3(x=-1, y=-1, z=-1),
            max_corner=Vector3(x=1, y=1, z=1)
        )
        # set start joint states
        if start_joint is not None:
            # unpack the dictionary to set start states
            joint_names = []
            joint_vals = []
            for joint_name, joint_val in start_joint.items():
                joint_names.append(joint_name)
                joint_vals.append(joint_val)
            # construct joint states
            start_joint_state = JointState()
            start_joint_state.header.stamp = self.node.get_clock().now().to_msg()
            start_joint_state.header.frame_id = 'base'
            start_joint_state.name = joint_names
            start_joint_state.position = joint_vals
            # construct robot state from joint states
            plan_start = RobotState()
            plan_start.joint_state = start_joint_state
            motion_plan_request.start_state = plan_start
        # set start joint based on current joint states
        else:
            pass
        # set goal joint states
        j_constraints = []
        for joint_name, goal_joint_val in goal_joint.items():
            j_constraint = JointConstraint(joint_name=joint_name,
                                           position=goal_joint_val,
                                           tolerance_above=0.01,
                                           tolerance_below=0.01,
                                           weight=1.0)
            j_constraints.append(j_constraint)
        goal_joint_constraints = [Constraints(name='',
                                  joint_constraints=j_constraints)]
        motion_plan_request.goal_constraints = goal_joint_constraints
        # set extra fields
        motion_plan_request.pipeline_id = 'ompl'
        motion_plan_request.planner_id = ''
        motion_plan_request.group_name = 'fer_manipulator'
        motion_plan_request.num_planning_attempts = 10
        motion_plan_request.allowed_planning_time = 5.0
        motion_plan_request.max_velocity_scaling_factor = 0.1
        motion_plan_request.max_acceleration_scaling_factor = 0.1
        # plan the path
        goal_msg = MoveGroup.Goal()
        goal_msg.request = motion_plan_request
        goal_msg.planning_options.plan_only = not execute
        plan_response = await self.plan_client.send_goal_async(goal_msg)
        self.node.get_logger().info(f'Received response goal handle: Accepted \
                                    ? {plan_response.accepted}')
        self.node.get_logger().info('Awaiting the result')
        planned_path = await plan_response.get_result_async()
        # save the path
        if save:
            self.save_plan(motion_plan_request, 'path1')
        
        return planned_path.result

    async def plan_path_pose(self, goal_pose: Pose,
                             start_pose: Optional[Pose] = None):
        pass

    async def plan_cartesian_path(self, goal_pose, start_pose=None):
        pass

    async def plan_path_named_pose(self, start_pose, name_config):
        pass

    # Methods to save load, execute paths

    async def execute_path(self, path):
        pass

    def save_plan(self, path, file_name):
        pass

    def load_plan(self, file_name):
        pass

    def inspect_plan(self, plan):
        pass

    async def move_action_callback(self, goal_handle):
        self.node.get_logger().info("Move Action Called. Goal Is")
        self.node.get_logger().info(f"{goal_handle.request}") # Do more to format this output nicely
        self.node.get_logger().info(f"--- End of request dump.----\n")
        self.node.get_logger().info("Forwarding the action to the move_group action server")
        response_goal_handle = await self._client.send_goal_async(
            goal_handle.request) 
        self.node.get_logger().info(f"Received response goal handle: Accepted? {response_goal_handle.accepted}")
        self.node.get_logger().info("Awaiting the result")
        response = await response_goal_handle.get_result_async()
        self.node.get_logger().info(f"Received the result: {response}")  # Do more formatting
        goal_handle.succeed()
        self.node.get_logger().info("Interception successful, returning the result")
        return response.result
