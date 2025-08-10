from dataclasses import dataclass
from typing import Optional


@dataclass
class State:
    """
    Keep the current state of the vehicle
    """

    instruction: str = ""

    x: float = 0  # 目标x坐标
    y: float = 0
    z: float = 0
    vel_x: float = 0  # 世界坐标系X轴方向速度
    vel_y: float = 0
    vel_z: float = 0
    vel_yaw: float = 0  # 世界坐标系偏航角速度s
    yaw: float = 0  # 目标朝向
    yaw_dot: float = 0

    image: Optional[str] = None
    pointcloud: Optional[list] = None

    updated_image: bool = False

    def update(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)

    @property
    def position(self):
        return self.x, self.y, self.z
