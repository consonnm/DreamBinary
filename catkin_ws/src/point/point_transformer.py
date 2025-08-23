from typing import Tuple

import numpy as np
from entity import Lidar


class PointTransformer:
    def __init__(self):
        self.lidar_pos = Lidar.position  # lidar position in base_link
        self.lidar_rot = np.radians(Lidar.orientation)  # lidar orientation in base_link

    def lidar2base(self, points: np.ndarray) -> np.ndarray:
        # 激光雷达到base_link的变换
        # 1. 先应用激光雷达的旋转 (Roll=180°, Pitch=0°, Yaw=0°)
        roll, pitch, yaw = self.lidar_rot

        # 旋转矩阵
        cos_r, sin_r = np.cos(roll), np.sin(roll)
        cos_p, sin_p = np.cos(pitch), np.sin(pitch)
        cos_y, sin_y = np.cos(yaw), np.sin(yaw)

        # 组合旋转矩阵 (ZYX顺序)
        R = np.array(
            [
                [cos_y * cos_p, cos_y * sin_p * sin_r - sin_y * cos_r, cos_y * sin_p * cos_r + sin_y * sin_r],
                [sin_y * cos_p, sin_y * sin_p * sin_r + cos_y * cos_r, sin_y * sin_p * cos_r - cos_y * sin_r],
                [-sin_p, cos_p * sin_r, cos_p * cos_r],
            ]
        )

        # 应用旋转
        rotated_points = np.dot(points, R.T)

        # 2. 然后应用平移
        transformed_points = rotated_points + np.array(self.lidar_pos)

        return transformed_points

    def base2lidar(self, points: np.ndarray) -> np.ndarray:
        # base_link到激光雷达的变换 (lidar2base的逆变换)
        # 1. 先应用平移的逆
        translated_points = points - np.array(self.lidar_pos)

        # 2. 然后应用旋转的逆
        roll, pitch, yaw = self.lidar_rot

        # 逆旋转矩阵
        cos_r, sin_r = np.cos(-roll), np.sin(-roll)
        cos_p, sin_p = np.cos(-pitch), np.sin(-pitch)
        cos_y, sin_y = np.cos(-yaw), np.sin(-yaw)

        # 组合逆旋转矩阵
        R_inv = np.array(
            [
                [cos_y * cos_p, cos_y * sin_p * sin_r - sin_y * cos_r, cos_y * sin_p * cos_r + sin_y * sin_r],
                [sin_y * cos_p, sin_y * sin_p * sin_r + cos_y * cos_r, sin_y * sin_p * cos_r - cos_y * sin_r],
                [-sin_p, cos_p * sin_r, cos_p * cos_r],
            ]
        ).T  # 转置得到逆矩阵

        # 应用逆旋转
        transformed_points = np.dot(translated_points, R_inv.T)

        return transformed_points

    def base2map(self, points: np.ndarray, robot_pos: Tuple[float, float, float], robot_yaw: float = 0) -> np.ndarray:
        robot_x, robot_y, robot_z = robot_pos
        # robot_yaw已经是弧度，不需要再次转换
        # robot_yaw = np.radians(robot_yaw)

        # base_link到map的变换
        cos_yaw = np.cos(robot_yaw)
        sin_yaw = np.sin(robot_yaw)

        # 旋转矩阵 (绕Z轴旋转)
        R = np.array([[cos_yaw, -sin_yaw, 0], [sin_yaw, cos_yaw, 0], [0, 0, 1]])

        # 应用旋转和平移
        rotated_points = np.dot(points, R.T)
        transformed_points = rotated_points + np.array([robot_x, robot_y, robot_z])

        return transformed_points

    def map2base(self, points: np.ndarray, robot_pos: Tuple[float, float, float], robot_yaw: float = 0) -> np.ndarray:
        robot_x, robot_y, robot_z = robot_pos
        # robot_yaw已经是弧度，不需要再次转换
        # robot_yaw = np.radians(robot_yaw)

        # map到base_link的变换 (base2map的逆变换)
        # 1. 先应用平移的逆
        translated_points = points - np.array([robot_x, robot_y, robot_z])

        # 2. 然后应用旋转的逆 (绕Z轴逆时针旋转)
        cos_yaw = np.cos(-robot_yaw)
        sin_yaw = np.sin(-robot_yaw)

        R_inv = np.array([[cos_yaw, -sin_yaw, 0], [sin_yaw, cos_yaw, 0], [0, 0, 1]])

        transformed_points = np.dot(translated_points, R_inv.T)

        return transformed_points
