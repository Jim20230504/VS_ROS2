import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 1. 启动 Realsense2 Camera 标准驱动
    # 需先安装: sudo apt install ros-humble-realsense2-camera
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
        ]),
        launch_arguments={
            'enable_pointcloud': 'true',  # 启用点云，MoveIt 需要用来避障
            'align_depth.enable': 'true', # 对齐深度图和彩色图
            'camera_name': 'camera'       # 命名空间
        }.items()
    )

    # 2. 发布手眼标定 TF (Eye-in-Hand)
    # 逻辑: base_link -> ... -> tool0 (法兰) -> camera_link
    # 请替换下面的 x y z qx qy qz qw 为您 calibrate_intrinsic.py 或 utils.py 中算出的值
    # 或者如果您有 4x4 矩阵，请先转换为 平移 + 四元数
    # 假设标定结果是从 法兰(tool0) 到 相机(camera_link) 的变换
    hand_eye_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='hand_eye_tf_broadcaster',
        arguments=[
            '0.05', '0.0', '0.10',   # x, y, z (示例值)
            '0', '0', '0', '1',      # qx, qy, qz, qw (示例值)
            'tool0',                 # 父坐标系 (机械臂末端法兰，需与 URDF 一致)
            'camera_link'            # 子坐标系 (Realsense 发布的 frame_id)
        ]
    )

    # 3. (可选) 启动 ArUco / CCT 检测节点
    # cct_detector = Node(...)

    return LaunchDescription([
        realsense_launch,
        hand_eye_tf,
    ])