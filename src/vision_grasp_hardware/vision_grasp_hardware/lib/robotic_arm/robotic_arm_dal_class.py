import numpy as np
from cct_detector import CCTDetector

class RoboticArm_:
    def __init__(self, multi_camera_):
        self.multi_camera_ = multi_camera_
        # 设置标定板参数
        self.width_calibration_board_ = 2
        self.height_calibration_board_ = 1
        self.cct_spacing_dis_ = 0.033
        self.code_list_ = [891, 893]

        # 用于标定的目标点
        self.points_xyz_src_ = [[] for _ in range(self.multi_camera_.num_of_cameras_)]
        self.points_xyz_dst_ = [[] for _ in range(self.multi_camera_.num_of_cameras_)]
        
        # CCT检测器
        self.cct_detector_ = CCTDetector(12)

    # 退出，关闭机械臂的连接
    def destory(self):
        pass

    # 相机和机械臂标定程序
    def calibrate(self, camera_index, arm_speed:float):
        pass

    def showCalibResult(self, multi_camera):
        pass

    # 获取机械臂位姿 [x, y, z, rx, ry, rz]
    def getArmPose(self):
        pass
    
    def armPause(self):
        pass

    def armContinue(self):
        pass

    def isArmArrival(self, target_pose):
        pass

    def moveStop(self):
        pass

    def moveArm(self, pose:list, arm_speed:float):
        pass

    def moveArmStopDown(self, pose:list, arm_speed:float, global_arm_pause):
        pass

    def computeTargetPose(self, target_center):
        pass

    def moveArmToInitPose(self, arm_speed:float):
        pass

    def moveArmToTargets(self, target_center, arm_speed:float):
        pass

    def moveArmZ(self, dz, arm_speed:float):
        pass

    def moveArmToAnotherArea(self, arm_speed:float):
        pass

    # 根据标定板的尺寸、间距信息以及编码列表 self.code_list_，为每个标定点计算出它在3D空间中的位置，并通过一个字典code_to_coords_hand将每个编码映射到对应的三维坐标。
    def create3DCoordinateGrid(self):
        calib_z = np.tile((np.arange(self.width_calibration_board_)[::-1] - (self.width_calibration_board_ - 1)/2.0).reshape(1, self.width_calibration_board_, 1),(self.height_calibration_board_, 1, 1)) * self.cct_spacing_dis_
        calib_x = np.tile((np.arange(self.height_calibration_board_) - (self.height_calibration_board_ - 1)/2.0).reshape(self.height_calibration_board_, 1, 1),(1, self.width_calibration_board_, 1)) * self.cct_spacing_dis_
        calib_y = np.zeros((self.height_calibration_board_, self.width_calibration_board_, 1))
        coords_list = np.concatenate((calib_x, calib_y, calib_z), axis=2).reshape(-1, 3)
        code_to_coords_hand = {key:value for key,value in zip(self.code_list_, coords_list)}

        return code_to_coords_hand
    
    