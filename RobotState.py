from moveit_msgs.srv import GetPositionIk, GetPositionFk
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from rclpy.node import Node

class RobotState:
    def __init__(self, node: Node):
        self.node = node
        self.ik_service = node.create_client(GetPositionIk, 'compute_ik')
        self.fk_service = node.create_client(GetPositionFk, 'compute_fk')

        self.joint_state_sub = node.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.current_joint_state = None

    def joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg

    async def compute_fk(self, fk_link_names, joint_state):
        if joint_state is None:
            joint_state = self.current_joint_state
        request = GetPositionFk.Request()
        request.fk_link_names = fk_link_names
        request.robot_state.joint_state = joint_state

        solution_fk = await self.fk_service.call_async(request)
        return solution_fk
    
    async def compute_ik(self, pose_stamped: PoseStamped, ik_link_name, group_name, joint_state):
        if joint_state is None:
            joint_state = self.current_joint_state
        request = GetPositionIk.Request()
        request.ik_request.group_name = group_name
        request.ik_request.pose_stamped.pose = pose_stamped
        request.ik_request.ik_link_name = ik_link_name
        request.ik_request.robot_state.joint_state = joint_state

        solution_ik = await self.ik_service.call_async(request)
        return solution_ik