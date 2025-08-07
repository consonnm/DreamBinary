from dataclasses import dataclass


@dataclass
class State:
    """
    Keep the current state of the vehicle
    """

    x: float  # 目标x坐标
    y: float
    z: float
    vel_x: float  # 世界坐标系X轴方向速度
    vel_y: float
    vel_z: float
    vel_yaw: float  # 世界坐标系偏航角速度s
    yaw: float  # 目标朝向
    yaw_dot: float

    def update(self, **kwargs):
        for key, value in kwargs.items():
            setattr(self, key, value)
