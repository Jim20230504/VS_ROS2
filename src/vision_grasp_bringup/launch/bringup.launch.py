import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # 1. 获取包路径
    pkg_bringup = get_package_share_directory('vision_grasp_bringup')
    pkg_perception = get_package_share_directory('vision_grasp_perception')
    
    # 2. 加载 URDF 和 SRDF
    urdf_file = os.path.join(pkg_bringup, 'config', 'rm65.urdf')
    srdf_file = os.path.join(pkg_bringup, 'config', 'rm65.srdf')
    
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()
    with open(srdf_file, 'r') as f:
        robot_srdf = f.read()
        
    robot_description = {'robot_description': robot_desc}
    robot_description_semantic = {'robot_description_semantic': robot_srdf}

    # 3. 启动 Move Group (核心规划节点)
    run_move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            os.path.join(pkg_bringup, 'config', 'moveit_controllers.yaml'),
            {'use_sim_time': False},
            # 允许规划场景监视器发布
            {'publish_planning_scene': True},
            {'publish_geometry_updates': True},
            {'publish_state_updates': True},
            {'publish_transforms_updates': True},
        ],
    )

    # 4. 启动 RViz (可视化) - 可选
    # rviz_config_file = os.path.join(pkg_bringup, 'config', 'moveit.rviz')
    run_rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[robot_description, robot_description_semantic],
        # arguments=['-d', rviz_config_file], # 如果你有保存好的 rviz 配置
    )

    # 5. 启动 Robot State Publisher (发布静态 TF 树)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description]
    )

    # 6. 启动 机械臂硬件驱动 (注意：这里去掉了 .py)
    arm_driver = Node(
        package='vision_grasp_hardware',
        executable='rm65_driver_node', # <--- 修正点：setup.py 中定义的名字
        name='rm65_driver',
        output='screen'
    )

    # 7. 启动 夹爪硬件驱动 (注意：这里去掉了 .py)
    gripper_driver = Node(
        package='vision_grasp_hardware',
        executable='gripper_driver_node', # <--- 修正点
        name='gripper_driver',
        output='screen'
    )
    
    # 8. 启动 感知层 (Realsense + TF)
    # 确保 perception 包已经编译通过并且 launch 文件存在
    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_perception, 'launch', 'perception.launch.py')
        )
    )

    # 定义启动顺序：先启动 State Publisher 和 Driver，再启动 MoveGroup
    return LaunchDescription([
        robot_state_publisher,
        arm_driver,
        gripper_driver,
        perception_launch,
        run_move_group_node,
        run_rviz_node
    ])