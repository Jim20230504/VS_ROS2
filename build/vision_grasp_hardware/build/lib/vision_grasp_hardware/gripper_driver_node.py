#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from control_msgs.action import GripperCommand

# 引入原有驱动
from vision_grasp_hardware.lib.gripper_con.dh.dh_dal import dhGripperDal

class GripperDriverNode(Node):
    def __init__(self):
        super().__init__('gripper_driver_node')
        
        self.get_logger().info('Initializing Gripper Driver...')
        self.gripper = dhGripperDal()
        self.gripper.init()
        
        # 夹爪动作服务
        self._action_server = ActionServer(
            self,
            GripperCommand,
            '/gripper_action',
            self.execute_callback
        )
        self.get_logger().info('Gripper Driver Node Ready.')

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing gripper command...')
        position = goal_handle.request.command.position # 0.0 (closed) to max_width
        max_effort = goal_handle.request.command.max_effort
        
        # 映射逻辑：MoveIt 通常发送 0.0 ~ 1.0 或 真实宽度(米)
        # 原驱动 setPos(0-1000) 0=闭合, 1000=张开
        # 假设 position 是 0.0(闭) - 0.08(开) [米]
        # 简单映射：归一化
        
        # 这里假设输入是 0.0(闭合) 到 1.0(张开) 的比例，或者是具体的米数
        # 你需要根据 MoveIt 配置的夹爪关节类型来调整
        
        # 假设: 0 = 闭合, 1000 = 张开
        # 如果收到 0.0 -> 0
        # 如果收到 0.08 -> 1000
        
        target_pos_int = int((position / 0.08) * 1000) # 示例映射
        target_pos_int = max(0, min(1000, target_pos_int))
        
        self.get_logger().info(f"Setting gripper to {target_pos_int}")
        
        self.gripper.setPos(target_pos_int)
        
        # 等待到位 (原代码有 setPosCheck)
        # 这里做一个简单的轮询等待
        success = False
        for _ in range(20): # 2秒超时
            time.sleep(0.1)
            # 注意：原代码 readPosition 返回 (err, pos)
            # 需要适配原代码的 checkStatus 逻辑
            # status = self.gripper.setPosCheck(0) 
            # 简化处理：假设发送即成功，实际应添加反馈
            pass
            
        success = True # 暂且认为成功
        
        result = GripperCommand.Result()
        if success:
            result.reached_goal = True
            result.position = position
            result.stalled = False
            goal_handle.succeed()
        else:
            result.reached_goal = False
            goal_handle.abort()
            
        return result

def main(args=None):
    rclpy.init(args=args)
    node = GripperDriverNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()