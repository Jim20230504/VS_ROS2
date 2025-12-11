import time
import sys
import os

# 假设 robotic_arm 包位于当前目录或系统路径中
# 如果在 ROS2 包内，建议在 setup.py 中处理引用，或者临时添加路径
try:
    from ..robotic_arm.rm_robot_interface import RmRobot
except ImportError:
    # 兼容直接运行测试的情况
    sys.path.append(os.path.join(os.path.dirname(__file__), 'robotic_arm'))
    # 注意：这里需要根据您实际上传的 robotic_arm 文件夹内的 __init__.py 结构调整导入
    # 假设您的库核心类是 RealManRobot 或类似名称，根据上下文推断调用方式
    pass

# 根据您的代码习惯，重新封装一个极其干净的类
class SimpleArmDal:
    def __init__(self, ip, port=8080):
        self.ip = ip
        self.port = port
        self.connected = False
        self.robot = None
        
        self._connect_robot()

    def _connect_robot(self):
        """初始化连接"""
        print(f"[ArmDal] Connecting to {self.ip}...")
        # 实例化原有的驱动类 (此处根据您的 SDK 实际类名调用)
        # 假设原 SDK 提供的入口是 RmRobot 或类似
        from robotic_arm.realman.realman_dal import RealmanArmDal 
        # 注意：这里我们继承或组合原有的 RealmanArmDal，但只用它的通信部分
        # 为了彻底解耦，建议直接实例化 SDK 底层的 API 类，而不是那个包含 Camera 的 Dal
        # 假设底层 API 是 RoboticArm
        
        from robotic_arm.robotic_arm import RoboticArm
        self.robot = RoboticArm(self.ip, self.port)
        
        # 建立连接
        ret = self.robot.rm_create_connection()
        if ret == 0:
            self.connected = True
            print("[ArmDal] Connected successfully.")
        else:
            print(f"[ArmDal] Connection failed with code {ret}")

    def get_joint_positions(self):
        """获取当前关节角（返回度数）"""
        if not self.connected:
            return None
        
        ret, joints = self.robot.rm_get_joint_degree()
        if ret == 0:
            return joints # list of floats
        return None

    def move_j(self, joint_angles_deg, speed=20):
        """
        关节空间运动
        :param joint_angles_deg: 6个关节角度的列表 (度)
        :param speed: 速度百分比 (1-100)
        """
        if not self.connected:
            return False
            
        # 调用底层 movej
        # 参数: (joints, speed, 0, 0, 1) -> 1=阻塞/等待到位? 视SDK定义而定
        # 建议使用非阻塞模式，通过 ROS Action 的 feedback 监控进度
        ret = self.robot.rm_movej(joint_angles_deg, speed, 0, 0, 1) 
        return ret == 0

    def move_stop(self):
        """急停"""
        if self.connected:
            self.robot.rm_move_stop()

    def disconnect(self):
        if self.connected:
            self.robot.rm_destory_connection()