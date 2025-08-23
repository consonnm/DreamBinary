from dataclasses import dataclass
from typing import Optional
import threading

import numpy as np


@dataclass
class State:
    """
    Keep the current state of the vehicle
    """
    def __init__(self):
        # ✅ 正确的实例属性赋值
        self.instruction: str = ""

        # 位置信息
        self.x: float = 0.0  # 当前x坐标
        self.y: float = 0.0  # 当前y坐标  
        self.z: float = 0.0  # 当前z坐标
        
        # 速度信息
        self.vel_x: float = 0.0  # 世界坐标系X轴方向速度
        self.vel_y: float = 0.0  # 世界坐标系Y轴方向速度
        self.vel_z: float = 0.0  # 世界坐标系Z轴方向速度
        self.vel_yaw: float = 0.0  # 世界坐标系偏航角速度
        
        # 姿态信息
        self.yaw: float = 0.0  # 当前朝向 (弧度)
        self.yaw_dot: float = 0.0  # 角加速度

        # 传感器数据
        self.image: Optional[str] = None  # Base64编码的图像数据

        # 状态标志
        self.updated_image: bool = False  # 图像更新标志
        
        # 任务管理
        self.tasks: list = []  # 任务队列
        self.current_task_index: int = 0  # 当前任务索引
        self.last_action: bool = False  # 最后动作标志
        
        
        # aruco相关信息
        self.detected_aruco = False  # 是否检测到Aruco标记
        self.aruco_position = None
        
        #中间目标点
        self.llm_target_detected = False  # 是否检测到中间目标点
        

        self.lidar_points: Optional[np.ndarray] = None
        self.base_points: Optional[np.ndarray] = None
        self.world_points: Optional[np.ndarray] = None
        
        # 里程计同步机制
        self.position_update_lock = threading.Lock()  # 添加互斥锁
        self.position_update_done = False  # 里程计更新标志

    def update(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)

    @property
    def position(self):
        return self.x, self.y, self.z
    
    def add_task(self, action, target=None):
        task = {"action": action}
        task["target"] = target
        self.tasks.append(task)
    
    def wait_for_odometry_update(self):
        """等待里程计更新，使用锁机制确保线程安全"""
        import rospy
        
        with self.position_update_lock:
            self.position_update_done = False
        
        # 等待里程计更新
        while True:
            with self.position_update_lock:
                if self.position_update_done:
                    break
            rospy.sleep(0.01)  # 10ms检查间隔
