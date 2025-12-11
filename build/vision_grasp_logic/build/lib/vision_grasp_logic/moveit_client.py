import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, PositionConstraint, OrientationConstraint
from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import SolidPrimitive, Mesh

class MoveItActionClient:
    def __init__(self, node, group_name="arm"):
        self.node = node
        self.group_name = group_name
        self.client = ActionClient(node, MoveGroup, 'move_action')
        
        self.node.get_logger().info(f"Waiting for MoveGroup action server ({group_name})...")
        self.client.wait_for_server()
        self.node.get_logger().info("MoveGroup action server connected.")

    def create_pose_goal(self, pose_stamped, tolerance_pos=0.01, tolerance_ori=0.05):
        """构建笛卡尔空间目标的 Goal"""
        goal = MoveGroup.Goal()
        goal.request.group_name = self.group_name
        goal.request.num_planning_attempts = 10
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.5
        goal.request.max_acceleration_scaling_factor = 0.5
        
        # 笛卡尔位置约束
        c1 = PositionConstraint()
        c1.header = pose_stamped.header
        c1.link_name = "link6" # 或者 "tool0"，需查阅 URDF
        c1.constraint_region.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tolerance_pos]))
        c1.constraint_region.primitive_poses.append(pose_stamped.pose)
        c1.weight = 1.0
        
        # 笛卡尔姿态约束
        c2 = OrientationConstraint()
        c2.header = pose_stamped.header
        c2.link_name = "link6"
        c2.orientation = pose_stamped.pose.orientation
        c2.absolute_x_axis_tolerance = tolerance_ori
        c2.absolute_y_axis_tolerance = tolerance_ori
        c2.absolute_z_axis_tolerance = tolerance_ori
        c2.weight = 1.0
        
        goal.request.goal_constraints.append(Constraints(position_constraints=[c1], orientation_constraints=[c2]))
        return goal

    def create_named_goal(self, target_name):
        """构建预定义姿态（如 'home', 'ready'）的 Goal"""
        goal = MoveGroup.Goal()
        goal.request.group_name = self.group_name
        # 在 SRDF 中定义的 joint_constraints 会被自动填充，但通过 Action 接口调用时
        # 我们通常需要手动构建 JointConstraint 列表，或者使用 MoveIt 的 helper
        # 这里为了简化，我们假设你知道目标关节角度，或者我们仅仅触发 planning
        # 注意: 纯 MoveGroup Action 接口不支持直接传字符串 "home"，需要查 SRDF 对应的关节角
        # 实际项目中，更推荐在 Parameter Server 读取 "home" 对应的关节角列表
        return None # 暂略，建议优先使用 Pose 或 Joint 列表

    def send_goal_async(self, goal):
        return self.client.send_goal_async(goal)