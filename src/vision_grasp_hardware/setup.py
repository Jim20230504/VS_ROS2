from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'vision_grasp_hardware'

setup(
    name=package_name,
    version='0.1.0',
    # find_packages 会自动包含 __init__.py 的子目录，确保 lib 被包含
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 如果有 launch 文件
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # 如果有 config 文件
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@todo.todo',
    description='Hardware driver nodes for RM65 and Gripper',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rm65_driver_node = vision_grasp_hardware.rm65_driver_node:main',
            'gripper_driver_node = vision_grasp_hardware.gripper_driver_node:main',
        ],
    },
)