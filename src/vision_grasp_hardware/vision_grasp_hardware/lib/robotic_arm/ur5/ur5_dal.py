from tslog_setting import logging
from robotic_arm.robotic_arm_dal_class import RoboticArm_
import urx
import time
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation as R
from tslog_setting import *
from robotic_arm.utils import findRigidTransform
from armCom import *

# 使用日志记录器
logger = logging.getLogger(__name__)
ARMSPEED_ACC = 0.2         # 移动速度0.15，加速度0.2


class UR5ArmDal(RoboticArm_):
    def __init__(self, multi_camera_):
        super().__init__(multi_camera_)   # 调用父类的__init__
        # 设置初始位姿，左右两区域各一个
        self.init_pose_a_ = [0.250, -0.460, 0.120, 1.576, -0.000, -0.005]
        self.init_pose_b_ = [-0.250, -0.460, 0.120, 1.576, -0.000, -0.005]

        # 过渡点, duanhuan
        self.pass_pose_ = [0.0, -0.90, 0.120, 1.576, 0.000, -0.005]

        # 设置机械臂标定位姿
        self.calibration_pose_ = [
                [
                    [0.200, -0.550, 0.120, 1.576, 0.000, -0.005],
                    [0.250, -0.550, 0.120, 1.576, 0.000, -0.005],
                    [0.300, -0.550, 0.120, 1.576, 0.000, -0.005],
                    [0.350, -0.550, 0.120, 1.576, 0.000, -0.005],
                    
                    [0.350, -0.600, 0.120, 1.576, 0.000, -0.005],
                    [0.300, -0.600, 0.120, 1.576, 0.000, -0.005],
                    [0.250, -0.600, 0.120, 1.576, 0.000, -0.005],
                    [0.200, -0.600, 0.120, 1.576, 0.000, -0.005],

                    [0.200, -0.650, 0.120, 1.576, 0.000, -0.005],
                    [0.250, -0.650, 0.120, 1.576, 0.000, -0.005],
                    [0.300, -0.650, 0.120, 1.576, 0.000, -0.005],
                    [0.350, -0.650, 0.120, 1.576, 0.000, -0.005],

                    [0.350, -0.700, 0.120, 1.576, 0.000, -0.005],
                    [0.300, -0.700, 0.120, 1.576, 0.000, -0.005],
                    [0.250, -0.700, 0.120, 1.576, 0.000, -0.005],
                    [0.200, -0.700, 0.120, 1.576, 0.000, -0.005],

                ],
                [
                    [-0.200, -0.700, 0.120, 1.576, 0.000, -0.005],
                    [-0.250, -0.700, 0.120, 1.576, 0.000, -0.005],
                    [-0.300, -0.700, 0.120, 1.576, 0.000, -0.005],
                    [-0.350, -0.700, 0.120, 1.576, 0.000, -0.005],
                    
                    [-0.350, -0.650, 0.120, 1.576, 0.000, -0.005],
                    [-0.300, -0.650, 0.120, 1.576, 0.000, -0.005],
                    [-0.250, -0.650, 0.120, 1.576, 0.000, -0.005],
                    [-0.200, -0.650, 0.120, 1.576, 0.000, -0.005],

                    [-0.200, -0.600, 0.120, 1.576, 0.000, -0.005],
                    [-0.250, -0.600, 0.120, 1.576, 0.000, -0.005],
                    [-0.300, -0.600, 0.120, 1.576, 0.000, -0.005],
                    [-0.350, -0.600, 0.120, 1.576, 0.000, -0.005],

                    [-0.350, -0.550, 0.120, 1.576, 0.000, -0.005],
                    [-0.300, -0.550, 0.120, 1.576, 0.000, -0.005],
                    [-0.250, -0.550, 0.120, 1.576, 0.000, -0.005],
                    [-0.200, -0.550, 0.120, 1.576, 0.000, -0.005],
                ],
            ]
        
        # 设置检测区域，相机正下方300mm x 300mm x 300mm
        self.area_size_ = np.array([0.4, 0.4, 0.3])
        self.area_centers_ = [np.array([0.25, -0.70, 0.15]), np.array([-0.25, -0.70, 0.15])]
        self.area_bounds_ = []
        for aera_center in self.area_centers_:
            min_bound = aera_center - self.area_size_ / 2.0
            max_bound = aera_center + self.area_size_ / 2.0
            self.area_bounds_.append((min_bound, max_bound))

        # 机械臂
        self.robotic_arm_ = urx.Robot("192.168.1.100")           # 连接机械臂
        self.robotic_arm_.set_payload(1.0, (0.0, 0.0, 0.09))

        self.exitFlag = False

    # 退出，关闭机械臂的连接
    def destory(self):
        """
        销毁机械臂控制，停止运动并关闭连接。

        Returns:
            bool: True 表示销毁成功, False 表示失败
        """
        try:
            self.robotic_arm_.stopl(acc=ARMSPEED_ACC)
            logger.info("机械臂已成功停止运动")
        except Exception as e:
            logger.error(f"停止机械臂运动时发生异常: {e}")
            return False

        try:
            self.robotic_arm_.close()
            logger.info("机械臂连接已成功关闭")
        except Exception as e:
            logger.error(f"关闭机械臂连接时发生异常: {e}")
            return False

        return True

    def calibrate(self, camera_index, arm_speed:float):
        """
        进行相机标定，计算机械臂末端到相机的变换矩阵。

        Args:
            camera_index (int): 需要标定的相机索引
            arm_speed: 机械臂运动速度

        Returns:
            bool: 标定是否成功
        """
        try:
            # 1. 生成3D坐标网格
            code_to_coords_hand = self.create3DCoordinateGrid()

            # 2. 清空旧的标定点数据
            self.points_xyz_src_[camera_index].clear()
            self.points_xyz_dst_[camera_index].clear()

            # 3. 设置工具坐标系
            self.robotic_arm_.set_tcp((0.0, 0.025, 0.0517, 0.0, 0.0, 0.0))        # 设置cct坐标系
            self.robotic_arm_.set_payload(1.0, (0.0, 0.0, 0.09))

            # 4. 遍历标定位姿
            for p in self.calibration_pose_[camera_index]:
                # 移动机械臂到目标位置
                self.robotic_arm_.movel(p, acc=ARMSPEED_ACC, vel=arm_speed, wait=False)
                time.sleep(5)     # 等待机械臂稳定
                
                # 拍照
                data_multi_camera = self.multi_camera_.captureData()
                image_rgb = data_multi_camera[camera_index][0]
                image_depth = data_multi_camera[camera_index][1]
        
                # 获取机械臂当前位姿
                self.current_pose_ = self.robotic_arm_.getl()
                logger.info(f"Pose : {self.current_pose_}")

                # 定义欧拉角，分别是绕Z轴、Y轴、X轴的旋转角度（弧度）
                euler_angles = [self.current_pose_[5], self.current_pose_[4], self.current_pose_[3]]   # 示例：绕Z轴旋转
                
                # 创建一个Rotation对象
                rotation_ = R.from_euler('ZYX', euler_angles, degrees=False)
                # 获取旋转矩阵
                rotation_matrix = rotation_.as_matrix()
                translation_matrix = np.expand_dims([self.current_pose_[0], self.current_pose_[1], self.current_pose_[2]], axis=1)
                # 检测CCT
                detect_result = self.cct_detector_.detect(image_rgb)

                # 5. 解析检测结果，转换到机械臂基座坐标系
                points_uv_src = []
                points_xyz_dst = []
                for code, ellipse_para in detect_result.items():
                    if code not in code_to_coords_hand.keys():
                        continue
                    points_uv_src.append(ellipse_para[0])
                    point_dst = np.matmul(code_to_coords_hand[code], rotation_matrix.T) + translation_matrix.T
                    points_xyz_dst.append(point_dst.reshape(-1))
            
                if not points_uv_src:
                    logger.warning("未找到匹配的CCT目标，跳过该点")
                    continue

                # 6. 计算3D坐标转换
                points_uv_src = np.array(points_uv_src)
                points_xyz_dst = np.array(points_xyz_dst)

                points_xyz_src, valid_flag = self.multi_camera_.points2dTo3d(camera_index, image_depth, points_uv_src)
                if valid_flag.sum() == 0:
                    logger.warning("无有效3D点，跳过该点")
                    continue
                    
                # 7. 仅保存有效点
                points_xyz_src = points_xyz_src[valid_flag]
                points_xyz_dst = points_xyz_dst[valid_flag]
                self.points_xyz_src_[camera_index].append(points_xyz_src)
                self.points_xyz_dst_[camera_index].append(points_xyz_dst)

                
            # 8. 计算刚性变换矩阵
            if not self.points_xyz_src_[camera_index]:
                logger.error(f"未能收集足够的数据点，标定失败 (相机索引 {camera_index})")
                return False

            points_xyz_src_all = np.concatenate(self.points_xyz_src_[camera_index], axis=0)
            points_xyz_dst_all = np.concatenate(self.points_xyz_dst_[camera_index], axis=0)

            if points_xyz_src_all.shape[0] <= 3:
                logger.error(f"点数不足，无法计算刚性变换 (相机索引 {camera_index})")
                return False
            
            rotation, translation = findRigidTransform(points_xyz_src_all, points_xyz_dst_all)
            self.multi_camera_.setCameraExtrinsicsParam(camera_index, rotation, translation)

            logger.info(f"成功更新第 {camera_index} 台相机外参")
            print(f"成功更新第 {camera_index} 台相机外参")

            return True

        except Exception as e:
            logger.error(f"相机标定过程中发生异常: {type(e).__name__} - {e}", exc_info=True)
            return False

    def showCalibResult(self):
        """
        显示相机标定结果，通过 Open3D 可视化点云数据。
        """
        try:
            points_xyz_src_in_camera = []
            points_xyz_src_in_table = []
          
            # 遍历所有相机
            for camera_id in range(self.multi_camera_.num_of_cameras_):
                camera_param = self.multi_camera_.getCameraParam(camera_id)
                if camera_param is None:
                    logger.warning(f"相机 {camera_id} 参数获取失败，跳过")
                    continue

                rotation_matrix, translation_matrix = camera_param.getExtrinsicsParam()
                if rotation_matrix is None or translation_matrix is None:
                    logger.warning(f"相机 {camera_id} 外参获取失败，跳过")
                    continue

                # 处理相机坐标系中的点
                multi_points_xyz_src = self.points_xyz_src_[camera_id]
                for t in range(len(multi_points_xyz_src)):
                    points_xyz_src = multi_points_xyz_src[t]
                    points_xyz_src_in_camera.append(points_xyz_src)
                    # points_xyz_src = np.concatenate([points_xyz_src, np.array([[0.0, 0.0, 0.0]])], axis=0)
                    points_xyz_src_tmp = np.matmul(points_xyz_src, rotation_matrix.T) + translation_matrix.T
                    points_xyz_src_in_table.append(points_xyz_src_tmp)

            points_xyz_dst_in_table = []
            for camera_id in range(self.multi_camera_.num_of_cameras_):
                multi_points_xyz_dst = self.points_xyz_dst_[camera_id]
                for t in range(len(multi_points_xyz_dst)):
                    points_xyz_dst_in_table.append(multi_points_xyz_dst[t])
            
            points = np.concatenate(points_xyz_src_in_camera + points_xyz_src_in_table + points_xyz_dst_in_table, axis=0)
            colors = np.array([[0.0,1.0,0.0]]*(len(points_xyz_src_in_camera)*2) + [[1.0,0.0,0.0]]*(len(points_xyz_src_in_table)*2) + [[0.0,0.0,1.0]]*(len(points_xyz_dst_in_table)*2))

            # 构建 Open3D 点云对象
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points)
            pcd.colors = o3d.utility.Vector3dVector(colors)

            # 坐标系
            axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.05, origin=[0, 0, 0])
            # 显示可视化结果
            o3d.visualization.draw_geometries([pcd, axis])

            logger.info("标定结果可视化成功")

        except Exception as e:
            logger.error(f"显示标定结果时发生异常: {type(e).__name__} - {e}", exc_info=True)


    def getArmPose(self):       
        """
        获取机械臂的当前位置（TCP 位姿）

        Returns:
            list: 机械臂的当前位姿 (x, y, z, rx, ry, rz)，如果获取失败则返回 None
        """
        try:
            self.robotic_arm_.set_tcp((0.0, 0.0, 0.22, 0.0, 0.0, 0.0))      
            self.robotic_arm_.set_payload(1.0, (0.0, 0.0, 0.09))
            current_pose = self.robotic_arm_.getl()
            logger.info(f"成功获取机械臂位姿: {current_pose}")
            return current_pose
            
        except Exception as e:
            logger.error(f"获取机械臂位姿时发生异常: {e}")
            return None

    def armPause(self):
        pass

    def armContinue(self):
        pass

    def isArmArrival(self, target_pose):
        """
        检查机械臂是否到达目标位置。

        Args:
            target_pose: 表示目标位置（x, y, z, rx, ry, rz）的列表。
        
        Returns:
            bool: 如果机械臂到达目标位置，则为True，如果没有，则为False，如果发生错误，则为None。
        """
        try:
            current_pose = self.robotic_arm_.getl()
            dis = np.linalg.norm((np.array(current_pose[0:3]) - np.array(target_pose[0:3])))
            # 判断是否到达目标位置
            if dis < 1e-3:
                # logger.info(f"机械臂到达目标位置: 当前位姿 {current_pose}, 目标位姿 {target_pose}, 距离: {dis:.4f}m")
                return True
            else:
                # logger.info(f"机械臂未到达目标位置: 当前位姿 {current_pose}, 目标位姿 {target_pose}, 距离: {dis:.4f}m")
                return False
        
        except Exception as e:
            logger.error(f"在检查机械臂是否到达目标位置时发生异常: {e}")
            return None
    
    def moveArm(self, pose:list, arm_speed:float):
        """
        控制机械臂移动到指定目标位姿
        
        Args:
            pose (List[float]): 目标位姿坐标列表（长度应≥3）
            arm_speed (float): 移动速度（单位：m/s，需 > 0）
        
        Returns:
            机械臂是否成功移动到目标位置，成功为True，失败为False
        
        Raises:
            AttributeError: 当依赖的硬件组件未初始化时抛出
        """

        try:
            # 安全限制：Z轴最小高度保护
            pose[2] = max(pose[2], 0.01)    

            # 发送移动指令
            self.robotic_arm_.movel(pose, ARMSPEED_ACC, arm_speed, wait=False)
            logger.info(f"移动指令已发送 | 目标位姿: {pose} | 速度: {arm_speed}m/s")
            
            is_arrival = False

            while self.exitFlag is False:
                if readQuitMsg() is True:
                    self.exitFlag = True
                    break

                is_arrival = self.isArmArrival(pose)
                if is_arrival == True:
                    break
                else:
                    time.sleep(0.1)

            if is_arrival == True:
                return True
            else:
                is_arrival = False
                return False

        except Exception as e:
            logger.critical(f"机械臂控制发生未处理异常: {str(e)}", exc_info=True)
            return False
        
    def moveArmStopDown(self, dz, arm_speed:float, global_arm_pause):
        """
        控制机械臂在放下的过程中，接受触觉传感器发送的触碰检测，收到消息后，停止继续向下的运动，返回初始位置。
        
        Args:
            dz (float): Z轴方向的位移量
            arm_speed (float): 移动速度（单位：m/s，>0）
        
        Returns:
            机械臂是否成功移动到目标位置，成功为True，失败为False
        
        Raises:
            AttributeError: 当依赖的硬件组件未初始化时抛出
        """
        try:
            current_pose = self.robotic_arm_.getl()
            target_pose = current_pose[0:2] + [current_pose[2] + dz] + current_pose[3:6]
           
            # 发送移动指令
            self.robotic_arm_.movel(target_pose, ARMSPEED_ACC, arm_speed, wait=False)
            logger.info(f"移动指令已发送 | 目标位姿: {target_pose} | 速度: {arm_speed}m/s")
            
            is_arrival = False
            exit_loop = 0
            
            while self.exitFlag is False:
                if global_arm_pause == True:    
                    try:
                        conMsg = mechanicalArmReadGraspMsg(True)
                        if conMsg == eMArmCmd.GRASP_ROBOT_COM_STOP_DOWN:
                            self.robotic_arm_.stopl(ARMSPEED_ACC)
                            global_arm_pause = False
                            exit_loop = 1        
                    except queue.Empty:
                        time.sleep(0.1)

                if exit_loop == 1:
                    exit_loop = 0
                    break

                if readQuitMsg() is True:
                    self.exitFlag = True
                    break
            
                is_arival = self.isArmArival(target_pose)
                if is_arival == True:
                    break
                else:
                    time.sleep(0.1)

            if exit_loop == 0:
                return True

            if is_arrival == True:
                return True
            else:
                is_arrival = False
                return False

        except Exception as e:
            logger.critical(f"机械臂控制发生未处理异常: {str(e)}", exc_info=True)
            return False
        
    def moveStop(self):
        """
        停止机械臂运动，并返回执行状态

        Returns:
            bool: 机械臂停止成功为True，否则为False。
        """
        try:
            self.robotic_arm_.stopl(ARMSPEED_ACC)
            logger.info(f"机械臂停止成功")
            return True  # 表示成功
        except Exception as e:
            logger.error(f"机械臂停止失败: {e}")
            return False  # 表示失败


    def computeTargetPose(self, target_center):
        """
        计算目标位置和机械臂姿态
        Args:
            target_center: 目标中心位置（x, y, z）。
        
        Returns:
            目标位姿 [x, y, z, rx, ry, rz]
        """
        try:
            current_pose = self.robotic_arm_.getl()
            init_t = np.array(current_pose[0:3])

            # 估算抓取时的姿态，RX
            direct_xyz = target_center - init_t
            direct_xyz_norm = np.linalg.norm(direct_xyz)
            direct_xyz_normalized = direct_xyz / direct_xyz_norm

            # 姿态限制
            rx_d = max(0.0, min(-1.0 * np.arcsin(direct_xyz_normalized[2]), 0.25))

            # 估算抓取时的姿态，RZ
            direct_xy = direct_xyz[0:2]
            direct_xy_norm = np.linalg.norm(direct_xy)
            direct_xy_normalized = direct_xy / direct_xy_norm
            rz_d = 1.0 * np.arcsin(direct_xy_normalized[0]) * 0.5

            t_pose = target_center.tolist() + [current_pose[3] + rx_d, current_pose[4] + rz_d, current_pose[5] + rz_d]
            return t_pose
        
        except Exception as e:
            logger.error(f"计算目标位姿时发生异常: {e}")
            return None

    def moveArmToInitPose(self, arm_speed:float):
        """
        将机械臂移动到初始姿态。
        
        Args:
            arm_speed: 移动速度（单位：m/s，>0）
        
        Returns:
            bool: 如果手臂成功移动到初始姿势为True，否则为False。
        """
        try:
            self.robotic_arm_.set_tcp((0.0, 0.0, 0.22, 0.0, 0.0, 0.0))  
            current_pose = self.robotic_arm_.getl()
            
            target_pose = self.init_pose_a_ if current_pose[0] >= 0 else self.init_pose_b_
            result = self.moveArm(target_pose, arm_speed)

            if result == True:
                logger.info(f"移动成功")
                return True
            else:
                logger.info(f"移动失败")
                return False
            
        except Exception as e:
            logger.error(f"在移动机械臂回到初始位置时发生异常: {e}")
            return False

    def moveArmToTargets(self, target_center, arm_speed:float):
        """
        移动机械臂至目标位置，先回到初始位置，再计算并移动到目标位置。

        Args:
            target_center: 目标中心位置
            arm_speed (float): 机械臂运动速度

        Returns:
            bool: 机械臂是否成功移动到目标位置
        """
        try:
            result = self.moveArmToInitPose(arm_speed)
            if result != True:
                logger.error(f"移动到初始位姿失败 [{result}]")
                return False

            t_pose = self.computeTargetPose(target_center)
            if t_pose is None:
                logger.error(f"计算目标位姿失败，目标位置: {target_center}")
                return False

            result_ = self.moveArm(t_pose, arm_speed)
            if result_ == True:
                logger.info("机械臂成功移动到目标位置")
                return True
            else:
                logger.error(f"移动到目标失败")
                return False
            
        except Exception as e:
            error_msg = f"移动机械臂到目标位置时发生异常: {type(e).__name__} - {e}"
            logger.error(error_msg, exc_info=True)
            return False

    def moveArmZ(self, dz, arm_speed:float):
        """
        沿Z轴移动机械臂。

        Args:
            dz (float): Z轴方向的位移量
            arm_speed (float): 移动速度（单位：m/s，>0）

        Returns:
            bool: 移动是否成功
        """
        try:
            current_pose = self.robotic_arm_.getl()
            target_pose = current_pose[0:2] + [current_pose[2] + dz] + current_pose[3:6]
            result = self.moveArm(target_pose, arm_speed)

            if result == True:
                logger.info(f"机械臂沿Z轴移动成功，目标Z: {target_pose[2]}")
                return True
            else:
                logger.warning(f"沿Z轴移动失败 ")
                return False

        except Exception as e:
            logger.error(f"沿Z轴移动机械臂时发生异常: {type(e).__name__} - {e}", exc_info=True)
            return False

    def moveArmToAnotherArea(self, arm_speed:float):
        """
        根据当前机械臂位置，移动到另一指定区域。

        Args:
            arm_speed (float): 机械臂移动速度

        Returns:
            bool: 是否成功移动到目标区域
        """
        try:
            # 1. 获取当前关节角度,当前位姿
            current_pose = self.robotic_arm_.getl()
            # 2. 选择目标区域并规划路径点
            if current_pose[0] > 0:
                area_target = self.area_centers_[1][0]  # 目标区域 B
                pass_poses = [
                    [self.init_pose_a_[0], self.pass_pose_[1], current_pose[2], current_pose[3], current_pose[4], current_pose[5]],
                    [0.0,                  self.pass_pose_[1], current_pose[2], current_pose[3], current_pose[4], current_pose[5]],
                    [self.init_pose_b_[0], self.pass_pose_[1], current_pose[2], current_pose[3], current_pose[4], current_pose[5]],
                ]
            else:
                area_target = self.area_centers_[0][0]  # 目标区域 A
                pass_poses = [
                    [self.init_pose_b_[0], self.pass_pose_[1], current_pose[2], current_pose[3], current_pose[4], current_pose[5]],
                    [0.0,                  self.pass_pose_[1], current_pose[2], current_pose[3], current_pose[4], current_pose[5]],
                    [self.init_pose_a_[0], self.pass_pose_[1], current_pose[2], current_pose[3], current_pose[4], current_pose[5]],
                ]

            # 3. 依次移动到各个路径点
            for p in pass_poses:
                result = self.moveArm(p, arm_speed)
                if result != True:
                    logger.warning(f"移动至中间位姿失败")
                    return False

            # 4. 移动到最终目标区域
            target_pose = [area_target, current_pose[1], current_pose[2]] + pass_poses[1][3:6]
            result = self.moveArm(target_pose, arm_speed)

            if result == True:
                logger.info(f"成功移动至目标区域: {'A' if area_target == self.area_centers_[0][0] else 'B'}")
                return True
            else:
                logger.warning(f"移动至目标区域失败")
                return False

        except Exception as e:
            logger.error(f"移动机械臂至另一区域时发生异常: {type(e).__name__} - {e}", exc_info=True)
            return False
