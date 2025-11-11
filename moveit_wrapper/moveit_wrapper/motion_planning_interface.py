"""MoveIt motion planning interface."""

from moveit_wrapper.MotionPlanner import MotionPlanner
from moveit_wrapper.planning_scene import PlanningScene
from moveit_wrapper.robot_state import RobotState


class Interface:
    """Central MoveIt and Gripper interface."""

    def __init__(self, node):
        """Initialize the MoveIt interface."""
        self.node = node
        self.robot_state = RobotState(node)
        self.scene = PlanningScene(node)
        self.planner = MotionPlanner(node, self.robot_state, self.scene)
        self.node.get_logger().info('MoveIt Interface ready (Planner + Scene + Gripper)')

    # ---- Motion planning wrappers ----
    async def plan_path_pose(self, *args, **kwargs):
        """Plan a path to a goal pose."""
        return await self.planner.plan_path_pose(*args, **kwargs)

    async def plan_path_joint(self, *args, **kwargs):
        """Plan a path to a goal joint configuration."""
        return await self.planner.plan_path_joint(*args, **kwargs)

    async def plan_cartesian_path(self, *args, **kwargs):
        """Plan a Cartesian path."""
        return await self.planner.plan_cartesian_path(*args, **kwargs)

    async def execute_trajectory(self, *args, **kwargs):
        """Execute a planned trajectory."""
        return await self.planner.execute_trajectory(*args, **kwargs)

    async def plan_path_named_pose(self, *args, **kwargs):
        """Plans a path to a named pose."""
        return await self.planner.plan_path_named_pose(*args, **kwargs)

    async def open_gripper(self):
        """Open the gripper."""
        return await self.planner.set_gripper('open')

    async def close_gripper(self):
        """Close the gripper."""
        return await self.planner.set_gripper('close')
