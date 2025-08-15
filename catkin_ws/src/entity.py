from typing import Tuple


class Robot:
    radius: float = 0.6
    height: float = 0.63
    max_velocity: float = 1.5
    max_acceleration: float = 3.0
    max_yaw_velocity: float = 6.28
    max_yaw_acceleration: float = 6.28

    safe_distance: float = 0.2


class Lidar:
    """
    地面小车搭载的雷达型号为 Livox MID360, 在车体坐标系下的位置为[ -0.011, 0.023, 0.480 ],
    姿态为[ 180.000, 0.000, 0.000 ]（分别代表滚转角 ROLL, PITCH, YAW, 角度制）
    """

    position: Tuple[float, float, float] = (-0.011, 0.023, 0.480)
    orientation: Tuple[float, float, float] = (180.000, 0.000, 0.000)
