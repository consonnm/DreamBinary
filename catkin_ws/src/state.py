from dataclasses import dataclass
from typing import Optional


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
        self.pointcloud: Optional[list] = None  # 点云数据

        # 状态标志
        self.updated_image: bool = False  # 图像更新标志
        
        # 任务管理
        self.tasks: list = []  # 任务队列
        self.current_task_index: int = 0  # 当前任务索引
        self.last_action: bool = False  # 最后动作标志
        self.detected_aruco = False  # 是否检测到Aruco标记
        
        # aruco相关信息
        self.aruco_detected = False
        self.aruco_position = None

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
