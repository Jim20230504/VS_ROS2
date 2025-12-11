#!/usr/bin/env python3
import numpy as np
from scipy.spatial.transform import Rotation as R

def matrix_to_tf_params(matrix):
    """
    将 4x4 变换矩阵转换为 static_transform_publisher 参数
    输出格式: x y z qx qy qz qw
    """
    # 提取平移
    x, y, z = matrix[0:3, 3]
    
    # 提取旋转并转换为四元数
    rotation_matrix = matrix[0:3, 0:3]
    r = R.from_matrix(rotation_matrix)
    qx, qy, qz, qw = r.as_quat()
    
    return x, y, z, qx, qy, qz, qw

if __name__ == "__main__":
    # === 在这里填入你标定算出的矩阵 ===
    # 示例矩阵
    calibrated_matrix = np.array([
        [ 0.0, -1.0,  0.0,  0.05],
        [ 1.0,  0.0,  0.0, -0.10],
        [ 0.0,  0.0,  1.0,  0.20],
        [ 0.0,  0.0,  0.0,  1.0 ]
    ])
    
    print("-" * 30)
    print("输入矩阵:")
    print(calibrated_matrix)
    print("-" * 30)
    
    x, y, z, qx, qy, qz, qw = matrix_to_tf_params(calibrated_matrix)
    
    print("ROS 2 static_transform_publisher 参数:")
    print(f"Arguments: {x:.5f} {y:.5f} {z:.5f} {qx:.5f} {qy:.5f} {qz:.5f} {qw:.5f}")
    print("-" * 30)
    print("Launch 文件可以直接复制以下内容:")
    print(f"arguments=['{x:.5f}', '{y:.5f}', '{z:.5f}', '{qx:.5f}', '{qy:.5f}', '{qz:.5f}', '{qw:.5f}', 'tool0', 'camera_link']")