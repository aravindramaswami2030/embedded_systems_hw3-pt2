"""Motion Planner Class."""
import pickle
from pathlib import Path
from typing import Optional

from moveit_wrapper.robot_state import RobotState as frRobotState

from geometry_msgs.msg import Pose, PoseStamped, Vector3

from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MotionPlanResponse,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
    WorkspaceParameters
    )
from moveit_msgs.srv import GetCartesianPath, GetCartesianPath_Response

from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node

from sensor_msgs.msg import JointState

from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import ExecuteTrajectory

class MotionPlanner:
    ...
    async def execute_trajectory(self, trajectory):
        """
        Execute a given planned trajectory.
        """
        goal_msg = ExecuteTrajectory.Goal()
        goal_msg.trajectory = trajectory

        goal_handle = await self.execute_client.send_goal_async(goal_msg)
        result = await goal_handle.get_result_async()
        return result.result


import yaml


class MotionPlanner():
    """Motion Planner class."""

    def __init__(self, node: Node, fr_robot_state: frRobotState):
        self.node = node
        self.fr_robot_state = fr_robot_state
        self.plan_client = ActionClient(self.node, MoveGroup, '/move_action',
                                        callback_group=MutuallyExclusiveCallbackGroup())
        self.cart_client = self.node.create_client(GetCartesianPath,
                                                   '/compute_cartesian_path',
                                                   callback_group=MutuallyExclusiveCallbackGroup())
        self.execute_client = ActionClient(self.node, ExecuteTrajectory,
                                           '/execute_trajectory',
                                           callback_group=MutuallyExclusiveCallbackGroup())
        if not self.plan_client.wait_for_server(timeout_sec=10):
            raise RuntimeError('move_action action server not ready')
        if not self.cart_client.wait_for_service(timeout_sec=10):
            raise RuntimeError('compute cartesian path is not available '
                               'after 10s')
        if not self.execute_client.wait_for_server(timeout_sec=10):
            raise RuntimeError('execute_trajectory server not available '
                               'after 10s')

    async def _get_start_state_from_pose(self, start_pose: Pose
                                         ) -> RobotState | None:
        """
        Compute a RobotState from a given start pose.
        """

        # Construct stamped pose for IK computation
        start_pose_stamped = PoseStamped()
        start_pose_stamped.pose = start_pose
        start_pose_stamped.header.stamp = self.node.get_clock().now().to_msg()
        start_pose_stamped.header.frame_id = 'base'

        # Compute IK
        ik_result = await self.fr_robot_state.compute_ik(start_pose_stamped,
                                                         ik_link_name='fer_hand_tcp',
                                                         group_name='fer_manipulator',
                                                         joint_state=None)

        # Fallback if IK fails
        if ik_result is None or ik_result.error_code.val != 1:
            self.node.get_logger().info(f'ik failed to find solution from \
                                        start pose: {start_pose}')
            return None

        # Return RobotState constructed from IK solution
        plan_start = RobotState()
        plan_start.joint_state = ik_result.solution.joint_state
        return plan_start

    # Methods to plan various paths

    async def plan_path_joint(self,  goal_joint: dict[str, float],
                              start_joint: Optional[dict[str, float]] = None,
                              save: bool = True,
                              execute: bool = False,
                              path_name: Optional[str] = None,
                              group_name: str = 'fer_manipulator'
                              ) -> MotionPlanResponse:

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

        # otherwise, leave field blank and Moveit will auto populate it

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
        motion_plan_request.group_name = group_name
        motion_plan_request.num_planning_attempts = 10
        motion_plan_request.allowed_planning_time = 5.0
        motion_plan_request.max_velocity_scaling_factor = 0.1
        motion_plan_request.max_acceleration_scaling_factor = 0.1
        # plan the path
        goal_msg = MoveGroup.Goal()
        goal_msg.request = motion_plan_request
        goal_msg.planning_options.plan_only = not execute
        goal_handle = await self.plan_client.send_goal_async(goal_msg)
        result = await goal_handle.get_result_async()
        # save the path
        if save and path_name is not None:
            self.save_plan(result.result, path_name)

        return result.result

    async def plan_path_pose(self, goal_pose: Pose,
                             start_pose: Optional[Pose] = None,
                             save: bool = True,
                             execute: bool = False,
                             path_name: Optional[str] = None,
                             group_name: str = 'fer_manipulator'
                             ) -> MotionPlanResponse | None:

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
        motion_plan_request.goal_constraints = [constraint]

        if start_pose is not None:
            # use RobotState to get starting joint angles
            plan_start = await self._get_start_state_from_pose(start_pose)
            if plan_start is None:
                return None
            motion_plan_request.start_state = plan_start

        # if start pose is not passed, moveit will populate it automatically

        # set optional planning parameters
        motion_plan_request.pipeline_id = 'ompl'
        motion_plan_request.planner_id = ''
        motion_plan_request.group_name = group_name
        motion_plan_request.num_planning_attempts = 10
        motion_plan_request.allowed_planning_time = 5.0
        motion_plan_request.max_velocity_scaling_factor = 0.1
        motion_plan_request.max_acceleration_scaling_factor = 0.1
        # plan the path
        goal_msg = MoveGroup.Goal()
        goal_msg.request = motion_plan_request
        goal_msg.planning_options.plan_only = not execute
        goal_handle = await self.plan_client.send_goal_async(goal_msg)
        result = await goal_handle.get_result_async()
        # save the path
        if save and path_name is not None:
            self.save_plan(result.result, path_name)

        return result.result

    async def plan_cartesian_path(self,
                                  goal_pose: Pose,
                                  start_pose: Optional[Pose] = None,
                                  save: bool = True,
                                  execute: bool = False,
                                  path_name: Optional[str] = None,
                                  group_name: str = 'fer_manipulator'
                                  ):

        if start_pose is None:
            start_pose_stamped = await self.fr_robot_state.end_effector_pose()
            start_pose = start_pose_stamped.pose

        # construct request to the service
        waypoints = [start_pose, goal_pose]
        request = GetCartesianPath.Request()
        request.header.frame_id = 'base'
        request.link_name = 'fer_hand_tcp'
        request.waypoints = waypoints
        request.max_step = 0.1
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        request.group_name = group_name
        # get cartesian path
        response = await self.cart_client.call_async(request)

        if save and path_name is not None:
            self.save_plan(response, path_name)

        if execute:
            goal_handle = ExecuteTrajectory.Goal()
            goal_handle.trajectory = response.solution
            goal_handle = await self.execute_client.send_goal_async(goal_handle)
            result = await goal_handle.get_result_async()
            return result.result    
        return response

    async def plan_path_named_pose(self, start_pose: Pose | None,
                                   configuration_path: str,
                                   configuration_name: str, save: bool = True,
                                   execute: bool = False
                                   ) -> MotionPlanResponse | None:
        with open(configuration_path, 'r') as f:
            params = yaml.safe_load(f)

        if configuration_name not in params:
            raise ValueError(f"Config '{configuration_name}' not found \
                             in {configuration_path}")

        # determine if this is a joint based or pose based configuration
        config_entry = params[configuration_name]
        path_type = config_entry.get('type')
        # use joint planner if end configuration is joint configuration
        if path_type == 'joint':
            goal_joint = config_entry['joints']
            if start_pose is None:
                start_joint = None
            else:
                start_state = await self._get_start_state_from_pose(start_pose)
                # invalid starting pose, return None
                if start_state is None:
                    return None
                # plan path with valid starting pose
                start_joint = dict(zip(start_state.joint_state.name,
                                       start_state.joint_state.position))
                
            plan_result = await self.plan_path_joint(goal_joint, start_joint,
                                                     save, execute)
        # use pose planner if end configuration is pose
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
    
    async def set_gripper(self, gripper_state: str,
                          ) -> MotionPlanResponse:

        while self.fr_robot_state.current_joint_state is None:
            pass

        goal_joint_state = self.fr_robot_state.current_joint_state
        # set gripper state
        gripper_joints = ['fer_finger_joint1', 'fer_finger_joint2']
        for j in gripper_joints:
            idx = goal_joint_state.name.index(j)
            if gripper_state == 'open':
                goal_joint_state.position[idx] = 0.035
            elif gripper_state == 'close':
                goal_joint_state.position[idx] = 0.0
        goal_joint_dict = dict(zip(goal_joint_state.name,
                                   goal_joint_state.position))
        # execute gripper state
        result = await self.plan_path_joint(goal_joint_dict,
                                            save=False,
                                            execute=True,
                                            group_name='hand')
        return result

    # Methods to save and inspect a plan

    def save_plan(self, plan_request: MotionPlanResponse |
                  GetCartesianPath_Response, file_name: str):
        file_path = Path(f"{file_name}.pkl")
        with open(file_path, 'wb') as file:
            pickle.dump(plan_request, file)

    def inspect_plan(self, file_name: str):
        # load pickle file containing the plan
        with open(file_name, 'rb') as f:
            plan = pickle.load(f)
        # print out the results to a log
        if isinstance(plan, MotionPlanResponse):
            self.node.get_logger().info(f'Error code: {plan.error_code}')
            self.node.get_logger().info(f'Start state: {plan.trajectory_start}')
            self.node.get_logger().info(f'Planned trajectory: {plan.trajectory}')
        elif isinstance(plan, GetCartesianPath_Response):
            self.node.get_logger().info(f'fraction: {plan.fraction}')
            self.node.get_logger().info(f'start_state: {plan.start_state}')
            self.node.get_logger().info(f'trajectory: {plan.solution}')
            self.node.get_logger().info(f'errror code: {plan.error_code}')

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


    async def execute_trajectory(self, traj):
            self.execute_client.wait_for_server()
            goal = ExecuteTrajectory.Goal()
            goal.trajectory = traj
            goal_handle = await self.execute_client.send_goal_async(goal)
            result = await goal_handle.get_result_async()
            return result.result