from moveit_wrapper.MotionPlanner import MotionPlanner
from moveit_wrapper.robot_state import RobotState

class Interface:
    def __init__(self, node):
        self.node = node
        self.planner = MotionPlanner(node)
        self.robot_state = RobotState(node)
        self.node.get_logger().info("MoveItInterface ready")

    async def plan_to_pose(self, pose):
        return await self.planner.plan_to_pose(pose)

    async def plan_path_joint(self, *args, **kwargs):
        return await self.planner.plan_path_joint(*args, **kwargs)

    async def execute_trajectory(self, *args, **kwargs):
        return await self.planner.execute_trajectory(*args, **kwargs)

    async def plan_path_named_pose(self, *args, **kwargs):
        return await self.planner.plan_path_named_pose(*args, **kwargs)
