
from rclpy.node import Node

from moveit_wrapper.MotionPlanner import MotionPlanner
from moveit_wrapper.robot_state import RobotState
from moveit_wrapper.planning_scene import PlanningScene



class MotionPlanningInterface:
    """Central MoveIt and Gripper interface."""

    def __init__(self, node):
        self.node = node
        self.robot_state = RobotState(node)
        self.scene = PlanningScene(node)
        self.planner = MotionPlanner(node, self.robot_state, self.scene)
        self.node.get_logger().info(" MoveIt Interface ready (Planner + Scene + Gripper)")

    # ---- Motion planning wrappers ----
    async def plan_path_pose(
        self,
        goal_pose,
        start_pose=None,
        save=True,
        execute=False,
        path_name=None,
        group_name='fer_manipulator',
    ):
        return await self.planner.plan_path_pose(
            goal_pose=goal_pose,
            start_pose=start_pose,
            save=save,
            execute=execute,
            path_name=path_name,
            group_name=group_name,
        )

    async def plan_path_joint(
        self,
        goal_joint,
        start_joint=None,
        save=True,
        execute=False,
        path_name=None,
        group_name='fer_manipulator',
    ):
        return await self.planner.plan_path_joint(
            goal_joint=goal_joint,
            start_joint=start_joint,
            save=save,
            execute=execute,
            path_name=path_name,
            group_name=group_name,
        )
    
    async def plan_cartesian_path(
        self,
        goal_pose,
        start_pose=None,
        save=True,
        execute=False,
        path_name=None,
        group_name='fer_manipulator',
        avoid_collision=True,
    ):
        return await self.planner.plan_cartesian_path(
            goal_pose=goal_pose,
            start_pose=start_pose,
            save=save,
            execute=execute,
            path_name=path_name,
            group_name=group_name,
            avoid_collision=avoid_collision,
        )

    async def plan_path_named_pose(
        self,
        start_pose,
        configuration_path,
        configuration_name,
        save=True,
        execute=False,
    ):
        return await self.planner.plan_path_named_pose(
            start_pose=start_pose,
            configuration_path=configuration_path,
            configuration_name=configuration_name,
            save=save,
            execute=execute,
        )
    
    async def execute_trajectory(self, traj):
        return await self.planner.execute_trajectory(traj)
    
    async def open_gripper(self):
        return await self.planner.set_gripper('open')

    async def close_gripper(self):
        return await self.planner.set_gripper('close')