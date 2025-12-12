from enum import Enum
from robotic_arm.realman.realman_dal import RealmanArmDal 
from robotic_arm.ur5.ur5_dal import UR5ArmDal
import os, sys
from tslog_setting import logging
from tslog_setting import setup_logging

# 使用日志记录器
logger = logging.getLogger(__name__)
setup_logging()

# 获取当前文件所在的目录，并将其父目录加入 sys.path
current_dir = os.path.dirname(os.path.abspath(__file__))
sys.path.append(current_dir)

class eRoboticArmType(Enum):
    ROBOTICARM_TYPE_REALMAN = 0     # 睿尔曼
    ROBOTICARM_TYPE_UR5 = 1         # UR5
    ROBOTICARM_TYPE_ELITE = 2       # 艾利特

def robotic_arm_register(type, multi_camera_, end_pose):
    if type == eRoboticArmType.ROBOTICARM_TYPE_REALMAN:
        logger.info("robotic_arm dal register realman")
        return RealmanArmDal(multi_camera_, end_pose)
    elif type == eRoboticArmType.ROBOTICARM_TYPE_UR5:
        logger.info("robotic_arm dal register ur5")
        return UR5ArmDal(multi_camera_, end_pose)
    else:
        logger.info(f"robotic_arm register err, type={type} not support")
        return None