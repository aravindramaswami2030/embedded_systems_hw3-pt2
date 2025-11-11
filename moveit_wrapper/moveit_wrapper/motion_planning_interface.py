from moveit_wrapper.MotionPlanner import MotionPlanner
from moveit_wrapper.robot_state import RobotState
from moveit_wrapper.planning_scene import PlanningScene



class Interface:
    """Central MoveIt and Gripper interface."""

    def __init__(self, node):
        self.node = node
        self.robot_state = RobotState(node)
        self.scene = PlanningScene(node)
        self.planner = MotionPlanner(node, self.robot_state, self.scene)
        self.node.get_logger().info(" MoveIt Interface ready (Planner + Scene + Gripper)")

    # ---- Motion planning wrappers ----
    async def plan_path_pose(self, *args, **kwargs):
        return await self.planner.plan_path_pose(*args, **kwargs)

    async def plan_path_joint(self, *args, **kwargs):
        return await self.planner.plan_path_joint(*args, **kwargs)
    
    async def plan_cartesian_path(self, *args, **kwargs):
        return await self.planner.plan_cartesian_path(*args, **kwargs)

    async def execute_trajectory(self, *args, **kwargs):
        return await self.planner.execute_trajectory(*args, **kwargs)

    async def plan_path_named_pose(self, *args, **kwargs):
        return await self.planner.plan_path_named_pose(*args, **kwargs)
    
    
    async def open_gripper(self):
        return await self.planner.set_gripper("open")

    async def close_gripper(self):
        return await self.planner.set_gripper("close")
