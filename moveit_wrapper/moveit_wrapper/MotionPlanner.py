"""Motion Planner Class."""
from typing import Optional

from geometry_msgs.msg import Pose, Vector3

from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MotionPlanResponse,
    RobotState,
    WorkspaceParameters,
    PositionConstraint,
    OrientationConstraint)
from moveit_msgs.srv import GetCartesianPath

from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node

from sensor_msgs.msg import JointState

import yaml

from pathlib import Path

class MotionPlanner():
    """Motion Planner class."""

    def __init__(self, node: Node):
        self.node = node
        self.plan_client = ActionClient(self.node, MoveGroup, 'move_action',
                                        callback_group=MutuallyExclusiveCallbackGroup())
        self.cart_client = self.node.create_client(GetCartesianPath, '/compute_cartesian_path',
                                                   callback_group=MutuallyExclusiveCallbackGroup())
        self.execute_client = ActionClient(self.node, ExecuteTrajectory, 'execute_trajectory', 
                                           callback_group=MutuallyExclusiveCallbackGroup())
        if not self.plan_client.wait_for_server(timeout_sec=10):
            raise RuntimeError('move_action action server not ready')
        if not self.cart_client.wait_for_service(timeout_sec=10):
            raise RuntimeError('compute cartesian path is not available after 10s')
        if not self.execute_client.wait_for_server(timeout_sec=10):
            raise RuntimeError('execute_trajectory server not available after 10s')
    
    # Methods to plan various paths

    async def plan_path_joint(self,  goal_joint: dict[str, float],
                              start_joint: Optional[dict[str, float]] = None,
                              save: bool = True,
                              execute: bool = False) -> MotionPlanResponse:
        
        motion_plan_request = MotionPlanRequest()
        # construct the workspace
        motion_plan_request.workspace_parameters = WorkspaceParameters(
            frame_id='base',
            min_corner=Vector3(x=-1.0, y=-1.0, z=-1.0),
            max_corner=Vector3(x=1.0, y=1.0, z=1.0)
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
        goal_handle = await self.plan_client.send_goal_async(goal_msg)
        self.node.get_logger().info(f'Received response goal handle: Accepted \
                                    ? {goal_handle.accepted}')
        self.node.get_logger().info('Awaiting the result')
        planned_path = await goal_handle.get_result_async()
        # save the path
        if save:
            self.save_plan(planned_path, 'path1')
        
        return planned_path.result 

    async def plan_path_pose(self, goal_pose: Pose,
                             start_pose: Optional[Pose] = None,
                             save: bool = True,
                             execute: bool = False) -> MotionPlanResponse:
        
        motion_plan_request = MotionPlanRequest()
        # construct the workspace
        motion_plan_request.workspace_parameters = WorkspaceParameters(
            frame_id='base',
            min_corner=Vector3(x=-1.0, y=-1.0, z=-1.0),
            max_corner=Vector3(x=1.0, y=1.0, z=1.0)
        )

        # check whether pose has position/orientation

        pos_supplied = (goal_pose.position.x == 0.0 and
                        goal_pose.position.y == 0.0 and
                        goal_pose.position.z == 0.0)
        orientation_supplied = (goal_pose.orientation.x == 0.0 and
                                goal_pose.orientation.y == 0.0 and
                                goal_pose.orientation.z == 0.0 and
                                goal_pose.orientation.w == 1.0)
        constraint = Constraints()
        constraint.name = ''
        # set goal pose
        if not pos_supplied:
            pos_c = PositionConstraint()
            pos_c.header.frame_id = 'base'
            pos_c.link_name = 'fer_hand_tcp'
            pos_c.target_point_offset = Vector3(x=0.0, y=0.0, z=0.0)
            sphere = SolidPrimitive()
            sphere.type = SolidPrimitive.SPHERE
            sphere.dimensions = [0.01]
            pos_c.constraint_region = BoundingVolume(
                primitives=[sphere],
                primitive_poses=[Pose(position=goal_pose.position)]
            )
            pos_c.weight = 1.0
            constraint.position_constraints = [pos_c]
        
        if not orientation_supplied:
            o_c = OrientationConstraint()
            o_c.header.frame_id = 'base'
            o_c.header.stamp = self.node.get_clock().now().to_msg()
            o_c.link_name = 'fer_hand_tcp'
            o_c.orientation = goal_pose.orientation
            o_c.absolute_x_axis_tolerance = 0.01
            o_c.absolute_y_axis_tolerance = 0.01
            o_c.absolute_z_axis_tolerance = 0.01
            constraint.orientation_constraints = [o_c]
        motion_plan_request.goal_constraints = constraint

        # set start pose
        start_angles = []
        joint_names = ['fer_joint1', 'fer_joint2', 'fer_joint3', 'fer_joint4',
                       'fer_joint5', 'fer_joint6', 'fer_joint7',
                       'fer_finger_joint1', 'fer_finger_joint2']
        if start_pose is not None:
            # call Robot state inverse kinematics to get joint angles from this state
            start_angles = []
            pass
        else:
            # call robot state to get current joint angles
            start_angles = []
            pass

        start_joint_state = JointState()
        start_joint_state.header.stamp = self.node.get_clock().now().to_msg()
        start_joint_state.header.frame_id = 'base'
        start_joint_state.name = joint_names
        start_joint_state.position = start_angles

        plan_start = RobotState()
        plan_start.joint_state = start_joint_state
        motion_plan_request.start_state = plan_start

        
        # set optional planning parameters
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
        goal_handle = await self.plan_client.send_goal_async(goal_msg)
        self.node.get_logger().info(f'Received response goal handle: Accepted \
                                    ? {goal_handle.accepted}')
        self.node.get_logger().info('Awaiting the result')
        planned_path = await goal_handle.get_result_async()
        # save the path
        if save:
            self.save_plan(motion_plan_request, 'path1')
        
        return planned_path.result

    async def plan_cartesian_path(self,
                                  goal_pose: Pose,
                                  start_pose: Optional[Pose] = None,
                                  save: bool = True,
                                  execute: bool = False):
        #TODO: Implement calls to Robot State to get start pose
        if start_pose is not None:
            # use this start pose
            pass
        else:
            # get current robot pose from Robot State
            pass

        waypoints = [start_pose, goal_pose]
        request = GetCartesianPath.Request()
        request.header.frame_id = 'base'
        request.link_name = 'fer_hand_tcp'
        request.waypoints = waypoints
        request.max_step = 0.1
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        request.group_name = 'fer_manipulator'
        self.node.get_logger().info('Requesting Cartesian path')
        response = await self.cart_client.call_async(request)
        self.node.get_logger().info(f"Path computed: {response.fraction*100:.1f}% success")

        if save:
            pass
            #TODO: Implement save functionality

        if execute:
            goal_handle = ExecuteTrajectory.Goal()
            goal_handle.trajectory = response.solution
            self.node.get_logger().info("Executing Cartesian path...")
            goal_handle = await self.execute_client.send_goal_async(goal_handle)
            goal_result = await goal_handle.get_result_async()
            return goal_result.result
        
        return response

    async def plan_path_named_pose(self, start_pose: Pose,
                                   configuration_path: str,
                                   configuration_name: str, save: bool = True,
                                   execute: bool = False):
        with open(configuration_path, 'r') as f:
            params = yaml.safe_load(f)

        if configuration_name not in params:
            raise ValueError(f"Config '{configuration_name}' not found \
                             in {configuration_path}")
        
        # determine if this is a joint based or pose based configuration
        config_entry = params[configuration_name]
        path_type = config_entry.get('type')

        if path_type == 'joint':
            goal_joint = config_entry['joints']
            if start_pose is None:
                start_joint = None
            else:
                # TODO: use Robot state IK to get these joint values
                start_joint = None

            plan_result = await self.plan_path_joint(goal_joint, start_joint,
                                                     save, execute)

        elif path_type == 'pose':
            goal_pose = Pose()
            goal_pose.position.x = config_entry['pose']['position']['x']
            goal_pose.position.y = config_entry['pose']['position']['y']
            goal_pose.position.z = config_entry['pose']['position']['z']
            goal_pose.orientation.x = config_entry['pose']['orientation']['x']
            goal_pose.orientation.y = config_entry['pose']['orientation']['y']
            goal_pose.orientation.z = config_entry['pose']['orientation']['z']
            goal_pose.orientation.w = config_entry['pose']['orientation']['w']

            plan_result = await self.plan_path_pose(goal_pose, start_pose,
                                                    save, execute)
        
        return plan_result
    
    async def execute_trajectory(self, traj):
        self.execute_client.wait_for_server()
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = traj
        goal_handle = await self.execute_client.send_goal_async(goal)
        result = await goal_handle.get_result_async()
        return result.result


    

    # Methods to save load, execute paths

    def save_plan(self, path, file_name):
        pass

    def load_plan(self, file_name):
        pass

    def inspect_plan(self, plan):
        pass

    def save_configuration(self, config_file: str, config_name: str,
                           config_data: dict | Pose):
        
        config_path = Path(config_file)
        # open the configuration file
        if config_path.exists():
            with open(config_path, 'r') as f:
                all_configs = yaml.safe_load(f) or {}
        else:
            all_configs = {}
        # extract configuration data
        if isinstance(config_data, Pose):
            configuration = {
                'type': 'pose',
                'pose': {
                    'position': {
                        'x': config_data.position.x,
                        'y': config_data.position.y,
                        'z': config_data.position.z
                    },
                    'orientation': {
                        'x': config_data.orientation.x,
                        'y': config_data.orientation.y,
                        'z': config_data.orientation.z,
                        'w': config_data.orientation.w
                    }

                }
            }
        else:
            configuration = {
                'type': 'joint',
                'joints': config_data
            }
        
        all_configs[config_name] = configuration
        # write new data to the file
        with open(config_path, 'w') as f:
            yaml.safe_dump(all_configs, f)


# left this in here because it is useful when setting up actions
    # async def move_action_callback(self, goal_handle):
    #     self.node.get_logger().info("Move Action Called. Goal Is")
    #     self.node.get_logger().info(f"{goal_handle.request}") # Do more to format this output nicely
    #     self.node.get_logger().info(f"--- End of request dump.----\n")
    #     self.node.get_logger().info("Forwarding the action to the move_group action server")
    #     response_goal_handle = await self._client.send_goal_async(
    #         goal_handle.request) 
    #     self.node.get_logger().info(f"Received response goal handle: Accepted? {response_goal_handle.accepted}")
    #     self.node.get_logger().info("Awaiting the result")
    #     response = await response_goal_handle.get_result_async()
    #     self.node.get_logger().info(f"Received the result: {response}")  # Do more formatting
    #     goal_handle.succeed()
    #     self.node.get_logger().info("Interception successful, returning the result")
    #     return response.result
