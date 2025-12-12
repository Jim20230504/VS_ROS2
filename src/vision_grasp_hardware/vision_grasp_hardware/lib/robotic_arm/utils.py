import numpy as np
import open3d as o3d
from tslog_setting import *
import shutil, os

# 使用日志记录器
logger = logging.getLogger(__name__)

def findRigidTransform(points_xyz_src, points_xyz_dst):
    assert points_xyz_src.shape[0] == points_xyz_dst.shape[0]
    
    # 计算质心
    mean_src = np.mean(points_xyz_src, axis=0, keepdims=True)
    mean_dst = np.mean(points_xyz_dst, axis=0, keepdims=True)

    # 移除质心
    src_points_centralized = points_xyz_src - mean_src # nx3
    dst_points_centralized = points_xyz_dst - mean_dst # nx3

    # 构造协方差矩阵 3x3
    covar_mat = np.matmul(src_points_centralized.T, dst_points_centralized)

    # SVD分解
    U, S, Vt = np.linalg.svd(covar_mat)

    # 计算旋转矩阵
    rotation = np.matmul(Vt.T, U.T)
    if np.linalg.det(rotation) < 0:
        rotation = np.matmul(Vt.T, np.matmul(np.diag([1.0, 1.0, -1.0]), U.T))
    
    # 计算平移向量
    translation = mean_dst.T - np.matmul(rotation, mean_src.T)

    return rotation, translation

def coarseDetect(np_pcd:np.ndarray):
    show_process = False
    axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.05, origin=[0, 0, 0])
    
    pcd_temp = o3d.geometry.PointCloud()
    pcd_temp.points = o3d.utility.Vector3dVector(np_pcd)

    # 下采样
    pcd_temp.points = pcd_temp.voxel_down_sample(0.002).points
    if show_process:
        o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=False)

    pcd_temp.points = pcd_temp.remove_statistical_outlier(nb_neighbors=50, std_ratio=1)[0].points
    if show_process:
        logger.info("过滤离群点")
        o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=False)
    
    # 点云聚类
    labels = np.array(pcd_temp.cluster_dbscan(eps=0.05, min_points=500, print_progress=False))
    np_pcd_pos = np.asarray(pcd_temp.points)
    bboxs = []
    if labels.shape[0] > 0:
        for i in range(labels.max() + 1):
            np_pcd_i = np_pcd_pos[labels == i]
            aabb = o3d.geometry.AxisAlignedBoundingBox.create_from_points(o3d.utility.Vector3dVector(np_pcd_i))
            min_bound = aabb.get_center() - aabb.get_half_extent()
            min_bound[2] = 0.0
            max_bound = aabb.get_center() + aabb.get_half_extent()
            aabb_extend = o3d.geometry.AxisAlignedBoundingBox(min_bound, max_bound)
            bboxs.append(aabb_extend)
    
    return bboxs

def pcd_filter(np_pcd:np.ndarray):
    show_process = False
    pcd_temp = o3d.geometry.PointCloud()
    pcd_temp.points = o3d.utility.Vector3dVector(np_pcd)
    axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.05, origin=[0, 0, 0])
    if show_process:
        logger.info("原始点云")
        o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=False)
    
    # # 下采样
    # pcd_temp.points = pcd_temp.voxel_down_sample(0.002).points
    # o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=False)

    # 估计法线
    pcd_temp.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.025, max_nn=36))
    if show_process:
        logger.info("估计法线")
        o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=True)

    # 过滤法线不合适的点
    points = np.asarray(pcd_temp.points)
    normals = np.asarray(pcd_temp.normals)
    # index_selected = np.logical_or(normals[:,2] > 0.9, np.logical_and(normals[:,2] > 0, normals[:,2] < 0.5))
    index_selected = normals[:,2] > 0.8
    pcd_temp.points = o3d.utility.Vector3dVector(points[index_selected])
    pcd_temp.normals = o3d.utility.Vector3dVector(normals[index_selected])
    if show_process:
        logger.info("过滤法线")
        o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=True)

    # 过滤离群点
    # pcd_temp.points = pcd_temp.remove_radius_outlier(nb_points=25, radius=0.005, print_progress=False)[0].points
    pcd_temp.points = pcd_temp.remove_statistical_outlier(nb_neighbors=50, std_ratio=1)[0].points
    if show_process:
        logger.info("过滤离群点")
        o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=False)

    pcd_np = np.asarray(pcd_temp.points)
    
    return pcd_np

def fineDetect(np_pcd:np.ndarray):
    bboxes = []
    coarse_bboxes = coarseDetect(np_pcd)
    if len(coarse_bboxes) > 0:
        logger.info("粗检测", len(coarse_bboxes))
        for bbox in coarse_bboxes:
            bbox_points = np.array(bbox.get_box_points())
            bbox_point_max = np.max(bbox_points, axis=0) + np.array([0.025, 0.025, 0.0])
            height_max = bbox_point_max[2]
            bbox_point_min = np.min(bbox_points, axis=0) - np.array([0.025, 0.025, -0.8 * height_max])
            points_selected_mask = np.all((np_pcd>=bbox_point_min) & (np_pcd<=bbox_point_max), axis=1)
            points_selected = np_pcd[points_selected_mask]
            fine_boxs = clusterPCD(points_selected)
            logger.info("细检测", len(fine_boxs))
            bboxes += fine_boxs

    return bboxes

def oneDetect(np_pcd:np.ndarray):
    pass
    height_max = np_pcd[:,2].max()
    points_selected_mask = (np_pcd[:,2] >= 0.8 * height_max) & (np_pcd[:,2] <= height_max)
    points_selected = np_pcd[points_selected_mask]
    if len(points_selected) < 100:
        return []
    
    # 构建一个空的点云对象
    pcd_temp = o3d.geometry.PointCloud()
    # 将NumPy数组转换为Open3D点云  
    pcd_temp.points = o3d.utility.Vector3dVector(points_selected)
    # 离群点过滤
    pcd_temp.points = pcd_temp.remove_statistical_outlier(nb_neighbors=30, std_ratio=0.6)[0].points

    # 估算外接框
    aabb = pcd_temp.get_axis_aligned_bounding_box()
    min_bound = aabb.get_center() - aabb.get_half_extent()
    min_bound[2] = 0.0
    max_bound = aabb.get_center() + aabb.get_half_extent()
    aabb_extend = o3d.geometry.AxisAlignedBoundingBox(min_bound, max_bound)
    return [aabb_extend]

def clusterPCD(np_pcd:np.ndarray):
    pcd_temp = o3d.geometry.PointCloud()
    pcd_temp.points = o3d.utility.Vector3dVector(np_pcd)
    # axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.05, origin=[0, 0, 0])
    # o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=False)
    labels = np.array(pcd_temp.cluster_dbscan(eps=0.05, min_points=500, print_progress=False))
    np_pcd_pos = np.asarray(pcd_temp.points)
    bboxs = []
    if labels.shape[0] > 0:
        for i in range(labels.max() + 1):
            np_pcd_i = np_pcd_pos[labels == i]
            aabb = o3d.geometry.AxisAlignedBoundingBox.create_from_points(o3d.utility.Vector3dVector(np_pcd_i))
            min_bound = aabb.get_center() - aabb.get_half_extent()
            min_bound[2] = 0.0
            max_bound = aabb.get_center() + aabb.get_half_extent()
            aabb_extend = o3d.geometry.AxisAlignedBoundingBox(min_bound, max_bound)
            bboxs.append(aabb_extend)
    return bboxs

def detectObject(np_pcd):
    pcd_filtered = pcd_filter(np_pcd)

    pcd_temp = o3d.geometry.PointCloud()
    pcd_temp.points = o3d.utility.Vector3dVector(pcd_filtered)
    
    # 下采样
    # pcd_temp.points = pcd_temp.voxel_down_sample(0.002).points

    # 估计法线
    # pcd_temp.estimate_normals(search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.01, max_nn=30))

    # points = np.asarray(pcd_temp.points)
    # normals = np.asarray(pcd_temp.normals)

    # index_selected = normals[:,2] > 0.8
    # pcd_temp.points = o3d.utility.Vector3dVector(points[index_selected])
    # pcd_temp.normals = o3d.utility.Vector3dVector(normals[index_selected])
    
    # 过滤离群点
    # pcd_temp.points = pcd_temp.remove_radius_outlier(nb_points=15, radius=0.005, print_progress=False)[0].points

    # 显示中间结果
    # axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.05, origin=[0, 0, 0])
    # o3d.visualization.draw_geometries([pcd_temp, axis], point_show_normal=True)
    
    # 点云聚类
    labels = np.array(pcd_temp.cluster_dbscan(eps=0.05, min_points=100, print_progress=False))
    np_pcd_pos = np.asarray(pcd_temp.points)
    bboxs = []
    if labels.shape[0] > 0:
        # logger.info("目标个数：", labels.max() + 1)
        for i in range(labels.max() + 1):
            np_pcd_i = np_pcd_pos[labels == i]
            aabb = o3d.geometry.AxisAlignedBoundingBox.create_from_points(o3d.utility.Vector3dVector(np_pcd_i))
            min_bound = aabb.get_center() - aabb.get_half_extent()
            min_bound[2] = 0.0
            max_bound = aabb.get_center() + aabb.get_half_extent()
            aabb_extend = o3d.geometry.AxisAlignedBoundingBox(min_bound, max_bound)
            bboxs.append(aabb_extend)
    return bboxs

def create_output_floder(folder):
    if os.path.exists(folder):
        shutil.rmtree(folder)
    os.makedirs(folder)
