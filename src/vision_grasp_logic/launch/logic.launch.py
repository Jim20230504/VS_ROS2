from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='vision_grasp_logic',
            executable='main_tree', # 需在 setup.py entry_points 中定义
            name='grasp_logic_node',
            output='screen',
            emulate_tty=True
        )
    ])