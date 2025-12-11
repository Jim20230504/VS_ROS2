#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

# 引入原有驱动库 (假设 lib 已正确放置在包路径下或通过 sys.path 添加)
# 这里的导入路径根据实际安装位置可能需要调整
from vision_grasp_hardware.lib.robotic_arm.realman.realman_dal import RealmanArmDal
# 注意：你需要修改 RealmanArmDal 使其不再依赖原项目中的 multi_camera_ 和全局变量
# 建议将 RealmanArmDal 中与视觉耦合的部分剥离，只保留运动控制

class RM65DriverNode(Node):
    def __init__(self):
        super().__init__('rm65_driver_node')
        
        # 声明参数
        self.declare_parameter('ip_address', '192.168.10.18')
        self.ip = self.get_parameter('ip_address').get_parameter_value().string_value
        
        # 初始化机械臂驱动
        self.get_logger().info(f'Connecting to RM65 at {self.ip}...')
        # 注意：这里我们传入 None 作为 camera，因为驱动层不应包含视觉逻辑
        # 你需要修改 RealmanArmDal 的 __init__ 方法以允许 camera 为 None
        # 或者创建一个精简版的 ArmDal 类
        self.arm_driver = RealmanArmDal(None, end_pose=[0,0,0]) 
        # 此时 RealmanArmDal 内部的 socket 连接应该已经建立
        
        # 定义关节名称 (需与 URDF 一致)
        self.joint_names = [
            'joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'
        ]
        
        # 创建发布者：关节状态
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        
        # 创建 Action Server：跟随关节轨迹 (MoveIt 接口)
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            '/rm65_arm_controller/follow_joint_trajectory',
            self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup()
        )
        
        # 定时器：以 50Hz 发布关节状态
        self.timer = self.create_timer(0.02, self.publish_joint_states)
        
        self.get_logger().info('RM65 Driver Node Started.')

    def publish_joint_states(self):
        """读取机械臂当前状态并发布"""
        try:
            # 调用原驱动获取角度 (需确认 getArmPose 返回的是弧度还是角度，ROS2 使用弧度)
            # 假设 getArmPose 返回 (pose, rotation, translation) 且内部调用了 rm_get_joint_degree
            # 这里最好直接调用 SDK 的 rm_get_joint_degree 并转为弧度
            ret, joint_angles_deg = self.arm_driver.robotic_arm_.rm_get_joint_degree()
            
            if ret == 0:
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = self.joint_names
                # 角度转弧度
                msg.position = [x * 3.1415926 / 180.0 for x in joint_angles_deg]
                self.joint_state_pub.publish(msg)
            else:
                self.get_logger().warning('Failed to get joint states from robot.')
                
        except Exception as e:
            self.get_logger().error(f'Error publishing joint states: {e}')

    def goal_callback(self, goal_request):
        self.get_logger().info('Received new trajectory goal')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Received cancel request')
        self.arm_driver.moveStop() # 调用急停
        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle):
        self.get_logger().info('Executing trajectory...')
        goal = goal_handle.request
        result = FollowJointTrajectory.Result()
        
        # 解析轨迹点
        # 注意：RealMan SDK 通常支持 MoveJ (点到点) 或透传
        # 为了简单起见，这里我们执行轨迹的最后一个点 (MoveIt 规划的最终目标)
        # 或者，更高级的做法是解析整条轨迹并通过 rm_movej_canfd_mode (透传) 下发
        
        # 简单方案：取最后一个点进行 MoveJ
        if not goal.trajectory.points:
            goal_handle.succeed()
            return result

        last_point = goal.trajectory.points[-1]
        target_positions = last_point.positions # 弧度
        
        # 弧度转角度
        target_deg = [x * 180.0 / 3.1415926 for x in target_positions]
        
        # 调用原驱动的 MoveJ 接口
        # 注意：你需要确保 RealmanArmDal 暴露了 move_joint 接口
        # 假设我们扩展了 RealmanArmDal 或直接调用内部 robotic_arm_
        try:
            # 速度设为 20% (可调整)
            ret = self.arm_driver.robotic_arm_.rm_movej(target_deg, 20, 0, 0, 1) 
            
            if ret == 0:
                self.get_logger().info('Trajectory execution succeeded')
                goal_handle.succeed()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            else:
                self.get_logger().error(f'Trajectory execution failed with code {ret}')
                goal_handle.abort()
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                
        except Exception as e:
            self.get_logger().error(f'Exception during trajectory execution: {e}')
            goal_handle.abort()
            result.error_code = -1

        return result

def main(args=None):
    rclpy.init(args=args)
    node = RM65DriverNode()
    executor = MultiThreadedExecutor()
    rclpy.spin(node, executor=executor)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()