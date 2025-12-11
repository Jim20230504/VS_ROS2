from setuptools import setup
import os
from glob import glob

package_name = 'vision_grasp_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name], # 确保目录下有 __init__.py
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装 Launch 文件
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # 安装 Config 文件 (URDF, SRDF, YAML) - 递归安装或指定后缀
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@todo.todo',
    description='Bringup package for Vision Grasp Project',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [],
    },
)