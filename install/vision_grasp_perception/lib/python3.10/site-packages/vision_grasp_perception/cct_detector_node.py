import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np

# 假设我们将定义一个简单的 Service 接口，或者复用 std_srvs
# 这里为了演示，我们使用一个 Topic 订阅 + 内部状态更新的方式，或者 Action
# 最简单的方式：订阅最新的图像，当收到 Trigger 请求时返回最近的检测结果

class CCTDetectorNode(Node):
    def __init__(self):
        super().__init__('cct_detector_node')
        self.bridge = CvBridge()
        
        # 订阅 Realsense 图像
        self.sub_image = self.create_subscription(
            Image, '/camera/color/image_raw', self.image_callback, 10)
        self.latest_image = None
        
        # 这里应该初始化您的 CCTDetector 类
        # from .cct_detector import CCTDetector
        # self.detector = CCTDetector(...) 
        
        self.get_logger().info("CCT Detector Node Started")

    def image_callback(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            # 如果需要实时检测，在这里调用 self.detector.detect(self.latest_image)
            # 并发布 PoseStamped
        except Exception as e:
            self.get_logger().error(f"Image convert failed: {e}")

def main():
    rclpy.init()
    node = CCTDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()