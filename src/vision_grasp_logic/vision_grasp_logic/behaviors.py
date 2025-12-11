import rclpy
import py_trees
import numpy as np
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import PoseStamped
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_pose
from .moveit_client import MoveItActionClient

# =========================================
# 基础行为 (复用之前的逻辑)
# =========================================

class MoveToPose(py_trees.behaviour.Behaviour):
    def __init__(self, name, node, blackboard_key="target_pose"):
        super().__init__(name)
        self.node = node
        self.key = blackboard_key
        self.blackboard = py_trees.blackboard.Blackboard()
        self.moveit = MoveItActionClient(node)
        self.current_goal_handle = None

    def update(self):
        if self.status != py_trees.common.Status.RUNNING:
            target_pose = self.blackboard.get(self.key)
            if not target_pose:
                self.node.get_logger().error(f"[{self.name}] No pose in blackboard: {self.key}")
                return py_trees.common.Status.FAILURE
            
            self.node.get_logger().info(f"[{self.name}] Moving...")
            goal = self.moveit.create_pose_goal(target_pose)
            future = self.moveit.send_goal_async(goal)
            
            # 简单阻塞等待 (生产环境建议用非阻塞)
            rclpy.spin_until_future_complete(self.node, future)
            self.current_goal_handle = future.result()
            
            if not self.current_goal_handle.accepted:
                self.node.get_logger().error(f"[{self.name}] Goal rejected")
                return py_trees.common.Status.FAILURE
            
            self._result_future = self.current_goal_handle.get_result_async()
            return py_trees.common.Status.RUNNING

        if self._result_future.done():
            res = self._result_future.result().result
            if res.error_code.val == 1: # SUCCESS
                return py_trees.common.Status.SUCCESS
            else:
                self.node.get_logger().error(f"[{self.name}] MoveIt Error: {res.error_code.val}")
                return py_trees.common.Status.FAILURE
        
        return py_trees.common.Status.RUNNING

class GripControl(py_trees.behaviour.Behaviour):
    def __init__(self, name, node, open=True):
        super().__init__(name)
        self.node = node
        self.open = open
        self.client = ActionClient(node, GripperCommand, '/gripper_action')

    def update(self):
        if self.status != py_trees.common.Status.RUNNING:
            self.node.get_logger().info(f"[{self.name}] {'Opening' if self.open else 'Closing'} Gripper")
            goal = GripperCommand.Goal()
            # 假设 0.08 是最大张开宽度 (米), 0.0 是闭合
            goal.command.position = 0.08 if self.open else 0.0
            goal.command.max_effort = 10.0
            
            future = self.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self.node, future)
            gh = future.result()
            self._res = gh.get_result_async()
            return py_trees.common.Status.RUNNING
        
        if self._res.done():
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING

# =========================================
# 感知行为 (新增 TF 变换)
# =========================================

class DetectObject(py_trees.behaviour.Behaviour):
    """
    等待 /detected_object 话题的消息，并将其转换到 base_link 坐标系
    """
    def __init__(self, name, node):
        super().__init__(name)
        self.node = node
        self.blackboard = py_trees.blackboard.Blackboard()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.received_msg = None

    def setup(self, **kwargs):
        # 订阅视觉节点的输出话题
        self.sub = self.node.create_subscription(
            PoseStamped, 
            '/detected_object_pose', 
            self.msg_callback, 
            10
        )

    def msg_callback(self, msg):
        self.received_msg = msg

    def update(self):
        self.node.get_logger().info(f"[{self.name}] Waiting for detection...")
        
        # 简单轮询：实际应使用事件驱动或带有超时的等待
        # 这里假设相机一直以一定频率发布检测结果
        rclpy.spin_once(self.node, timeout_sec=0.1) 

        if self.received_msg:
            try:
                # 核心逻辑：将相机坐标系的 Pose 转换到 机械臂基座 (base_link)
                # 确保 target_frame 与你的 URDF 根节点一致
                transform = self.tf_buffer.lookup_transform(
                    'base_link', 
                    self.received_msg.header.frame_id, 
                    rclpy.time.Time()
                )
                transformed_pose = do_transform_pose(self.received_msg, transform)
                
                self.blackboard.set("object_pose", transformed_pose)
                self.node.get_logger().info(f"[{self.name}] Object detected at: {transformed_pose.pose.position}")
                
                self.received_msg = None # 重置，避免重复处理同一帧
                return py_trees.common.Status.SUCCESS
            
            except Exception as e:
                self.node.get_logger().warn(f"[{self.name}] TF Transform failed: {e}")
                return py_trees.common.Status.RUNNING
        
        return py_trees.common.Status.RUNNING

# =========================================
# 计算行为 (新增位姿计算)
# =========================================

class ComputeGraspPose(py_trees.behaviour.Behaviour):
    """
    输入: object_pose
    输出: pre_grasp_pose, grasp_pose, lift_pose
    逻辑: 保持位置不变，将姿态修正为垂直向下（或其他抓取方向），并添加 Z 轴偏移
    """
    def __init__(self, name, node):
        super().__init__(name)
        self.node = node
        self.blackboard = py_trees.blackboard.Blackboard()

    def update(self):
        obj_pose = self.blackboard.get("object_pose")
        if not obj_pose:
            return py_trees.common.Status.FAILURE

        # 1. 定义抓取姿态 (Rotation)
        # 假设我们希望夹爪垂直向下抓取。
        # 在 ROS 标准坐标系中，末端执行器 Z 轴通常指向外，X 轴指向夹爪闭合方向 (需核实 URDF)
        # 垂直向下通常意味着末端 Z 轴指向世界坐标 -Z
        # 这里使用 scipy 构建一个固定的四元数 (垂直向下)
        r = R.from_euler('xyz', [180, 0, 0], degrees=True) # 示例：绕X转180度
        qx, qy, qz, qw = r.as_quat()

        # 2. 构建 Grasp Pose (物体中心)
        grasp_pose = PoseStamped()
        grasp_pose.header = obj_pose.header
        grasp_pose.pose.position = obj_pose.pose.position
        grasp_pose.pose.orientation.x = qx
        grasp_pose.pose.orientation.y = qy
        grasp_pose.pose.orientation.z = qz
        grasp_pose.pose.orientation.w = qw

        # 3. 构建 Pre-Grasp Pose (物体上方 10cm)
        pre_grasp_pose = PoseStamped()
        pre_grasp_pose.header = obj_pose.header
        pre_grasp_pose.pose.position.x = obj_pose.pose.position.x
        pre_grasp_pose.pose.position.y = obj_pose.pose.position.y
        pre_grasp_pose.pose.position.z = obj_pose.pose.position.z + 0.10 # 偏移 10cm
        pre_grasp_pose.pose.orientation = grasp_pose.pose.orientation

        # 4. 构建 Lift Pose (抓取后抬起)
        lift_pose = PoseStamped()
        lift_pose.header = obj_pose.header
        lift_pose.pose.position.x = obj_pose.pose.position.x
        lift_pose.pose.position.y = obj_pose.pose.position.y
        lift_pose.pose.position.z = obj_pose.pose.position.z + 0.20 # 抬起 20cm
        lift_pose.pose.orientation = grasp_pose.pose.orientation

        # 写入黑板
        self.blackboard.set("grasp_pose", grasp_pose)
        self.blackboard.set("pre_grasp_pose", pre_grasp_pose)
        self.blackboard.set("lift_pose", lift_pose)
        
        self.node.get_logger().info(f"[{self.name}] Computed grasp path.")
        return py_trees.common.Status.SUCCESS