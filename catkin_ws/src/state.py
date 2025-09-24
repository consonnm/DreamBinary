from dataclasses import dataclass
from typing import Optional, List
import threading
from collections import deque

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
        self.updated_image_aruco: bool = False  # ArUco检测用图像更新标志
        self.updated_image_llm: bool = False  # LLM检测用图像更新标志
        
        # 任务管理
        self.tasks: list = []  # 任务队列
        self.current_task_index: int = 0  # 当前任务索引
        self.last_action: bool = False  # 最后动作标志
        
        
        # aruco相关信息
        self.detected_aruco = False  # 是否检测到Aruco标记
        self.aruco_position = None
        
        #中间目标点
        self.llm_target_detected = False  # 是否检测到中间目标点
        
        # 角度调整控制
        self.adjusting_heading = False  # 是否正在进行角度调整
        
        # 避障控制
        self.avoiding_obstacle = False  # 是否正在避障
        
        

        self.lidar_points: Optional[np.ndarray] = None
        self.base_points: Optional[np.ndarray] = None
        self.world_points: Optional[np.ndarray] = None
        
        # 里程计同步机制
        self.position_update_lock = threading.Lock()  # 添加互斥锁
        self.position_update_done = False  # 里程计更新标志
        
        # 多帧点云历史缓存
        self.max_frame_history = 5  # 保存最近5帧
        self.world_points_history = deque(maxlen=self.max_frame_history)  # 世界坐标点云历史
        self.min_frames_for_fusion = 2  # 至少2帧才进行融合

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
    
    def add_world_points_frame(self, world_points: np.ndarray):
        """添加一帧世界坐标点云到历史缓存"""
        if world_points is not None and len(world_points) > 0:
            self.world_points_history.append(world_points.copy())
    
    def has_enough_frames(self) -> bool:
        """检查是否有足够的帧数进行多帧融合"""
        return len(self.world_points_history) >= self.min_frames_for_fusion
    
    def get_recent_world_frames(self) -> List[np.ndarray]:
        """获取最近的世界坐标点云帧"""
        return list(self.world_points_history)
