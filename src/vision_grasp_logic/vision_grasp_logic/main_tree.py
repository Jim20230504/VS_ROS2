import rclpy
import py_trees
import py_trees_ros
from .behaviors import MoveToPose, GripControl, DetectObject, ComputeGraspPose

def create_root(node):
    """
    构建行为树结构:
    Root (Sequence)
      |-> Open Gripper
      |-> Detect Object (Writes 'object_pose')
      |-> Compute Grasp Poses (Reads 'object_pose', Writes 'pre_grasp', 'grasp', 'lift')
      |-> Move to Pre-Grasp (Reads 'pre_grasp_pose')
      |-> Move to Grasp (Reads 'grasp_pose')
      |-> Close Gripper
      |-> Lift Arm (Reads 'lift_pose')
    """
    
    # --- 实例化行为节点 ---
    
    # 1. 准备阶段
    step_open = GripControl("Open Gripper", node, open=True)
    
    # 2. 感知阶段
    # 注意：DetectObject 会等待直到收到 topic 消息，建议配合超时装饰器使用
    step_detect = DetectObject("Visual Detection", node)
    
    # 3. 规划计算
    step_compute = ComputeGraspPose("Compute Trajectory", node)
    
    # 4. 执行抓取
    step_move_pre = MoveToPose("Move to Pre-Grasp", node, blackboard_key="pre_grasp_pose")
    step_move_grasp = MoveToPose("Move to Grasp", node, blackboard_key="grasp_pose")
    step_close = GripControl("Close Gripper", node, open=False)
    step_lift = MoveToPose("Lift Up", node, blackboard_key="lift_pose")
    
    # --- 组合树结构 ---
    
    # 我们使用 Sequence (序列)，只要有一个失败，整体就停止
    root = py_trees.composites.Sequence("Grasp Task Sequence", memory=True)
    
    root.add_children([
        step_open,
        step_detect,
        step_compute,
        step_move_pre,
        step_move_grasp,
        step_close,
        step_lift
    ])
    
    return root

def main():
    rclpy.init()
    node = rclpy.create_node("vision_grasp_logic_node")
    
    # 创建树
    root = create_root(node)
    tree = py_trees_ros.trees.BehaviourTree(root)
    tree.setup(node=node)
    
    node.get_logger().info("Behavior Tree Started. Waiting for detection...")
    
    try:
        # 循环运行树 (10Hz)
        tree.tick_tock(period_ms=100)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        tree.shutdown()
        rclpy.shutdown()

if __name__ == '__main__':
    main()