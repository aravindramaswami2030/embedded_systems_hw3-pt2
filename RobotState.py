from moveit_msgs.srv import GetPositionIK, GetPositionFK
from moveit_msgs.msg import RobotState as MoveItRobotState
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from rclpy.node import Node

class RobotState:
    def __init__(self, node: Node):
        self.node = node
        self.ik_service = node.create_client(GetPositionIK, 'compute_ik')
        self.fk_service = node.create_client(GetPositionFK, 'compute_fk')

        self.joint_state_sub = node.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.current_joint_state = None

    def joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg

    async def end_effector_pose(self, ee_tf: str = 'fer_hand_tcp', frame: str = 'base') -> PoseStamped: 
        robot_state = MoveItRobotState()
        robot_state.joint_state = self.current_joint_state
        robot_state.is_diff = False

        request = GetPositionFK.Request()
        request.header.frame_id = frame
        request.fk_link_names = [ee_tf]
        request.robot_state = robot_state

        response = await self.fk_service.call_async(request)
        return response.pose_stamped[0]

    async def compute_fk(self, fk_link_names, joint_state):
        if joint_state is None:
            joint_state = self.current_joint_state
        request = GetPositionFK.Request()
        request.fk_link_names = fk_link_names
        request.robot_state.joint_state = joint_state

        solution_fk = await self.fk_service.call_async(request)
        return solution_fk
    
    async def compute_ik(self, pose_stamped: PoseStamped, ik_link_name, group_name, joint_state):
        if joint_state is None:
            joint_state = self.current_joint_state
        request = GetPositionIK.Request()
        request.ik_request.group_name = group_name
        request.ik_request.pose_stamped = pose_stamped
        request.ik_request.ik_link_name = ik_link_name
        request.ik_request.robot_state.joint_state = joint_state

        solution_ik = await self.ik_service.call_async(request)
        return solution_ik