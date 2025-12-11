from setuptools import setup
import os
from glob import glob

package_name = 'vision_grasp_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装 launch 文件
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # 安装 config 文件
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@todo.todo',
    description='Camera and Perception Nodes',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cct_service_node = vision_grasp_perception.cct_service_node:main',
            # 如果你有把 TF 广播写成 Python 节点
            # 'hand_eye_tf_broadcaster = vision_grasp_perception.hand_eye_tf_broadcaster:main', 
        ],
    },
)