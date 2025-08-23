import numpy as np
import open3d as o3d
from entity import Robot
from logger_config import log


class PointProcessor:
    def __init__(self):
        self.cluster_tolerance = 0.02  # 2cm距离阈值
        self.min_cluster_size = 100  # 最小点数
        self.max_cluster_size = 25000  # 最大点数

    def filter_points(self, lidar_points, base_points, world_points, min_height=0.0, max_height=1.0, min_distance=0.0, max_distance=20.0, enable_fov_filter=True):
        """
        Filter points based on height and distance criteria

        Args:
            lidar_points: Lidar coordinate points
            base_points: Base coordinate points 
            world_points: World coordinate points
            min_height: Minimum height threshold (points below this are filtered out)
            min_distance: Minimum distance from origin (points closer are filtered out)
            max_distance: Maximum distance from origin (points farther are filtered out)

        Returns:
            Tuple of (filtered_lidar_points, filtered_base_points, filtered_world_points)
        """

        if base_points is None or len(base_points) == 0:
            return lidar_points, base_points, world_points
            
        max_height = min(max_height, Robot.height + Robot.safe_distance)
        # 调整最小距离，确保过滤掉机器人内部点云
        min_distance = max(min_distance, Robot.radius + 0.2)

        # Filter condition 1: height above minimum threshold
        height_mask = (base_points[:, 2] > min_height) & (base_points[:, 2] < max_height)

        # Filter condition 2: distance within valid range (3D distance)
        distances_3d = np.sqrt(base_points[:, 0] ** 2 + base_points[:, 1] ** 2 + base_points[:, 2] ** 2)
        distance_mask = (distances_3d > min_distance) & (distances_3d < max_distance)

        # Filter condition 3: robot self (filter out points within robot's cylindrical footprint)
        # 使用2D距离进行机器人footprint过滤，增大安全半径
        distances_2d = np.sqrt(base_points[:, 0] ** 2 + base_points[:, 1] ** 2)
        safety_radius = Robot.radius + 0.3  # 增加0.3m安全距离
        robot_footprint_mask = distances_2d > safety_radius

        # Combine filter conditions
        valid_mask = distance_mask & robot_footprint_mask & height_mask
        # log(f"Filtered points: {np.sum(valid_mask)} valid out of {len(base_points)} total")
        
        # Apply mask to all point arrays
        filtered_base_points = base_points[valid_mask]
        filtered_lidar_points = lidar_points[valid_mask] if lidar_points is not None else None
        filtered_world_points = world_points[valid_mask] if world_points is not None else None
        
        return filtered_lidar_points, filtered_base_points, filtered_world_points

    def detect_obstacles(self, world_points: np.ndarray):
        """
        障碍物检测：使用DBSCAN聚类分割

        Args:
            world_points: 世界坐标系下的点云数据

        Returns:
            List of obstacle point clouds
        """
        if world_points is None or len(world_points) == 0:
            return []

        # 转换为Open3D点云
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(world_points)

        # 使用Open3D的DBSCAN聚类
        labels = np.array(cloud.cluster_dbscan(eps=self.cluster_tolerance, min_points=10, print_progress=False))

        # 过滤噪声点（标签为-1）
        max_label = labels.max()
        if max_label < 0:
            return []

        obstacles = []
        points = np.asarray(cloud.points)

        for i in range(max_label + 1):
            # 获取属于当前聚类的点
            cluster_mask = labels == i
            cluster_points = points[cluster_mask]

            # 检查聚类大小
            if len(cluster_points) < self.min_cluster_size or len(cluster_points) > self.max_cluster_size:
                continue

            # 创建障碍物点云
            obstacle_cloud = o3d.geometry.PointCloud()
            obstacle_cloud.points = o3d.utility.Vector3dVector(cluster_points)
            obstacles.append(obstacle_cloud)

        return obstacles

    def get_obstacle_positions(self, obstacles):
        """
        从障碍物点云中提取位置信息，用于路径规划

        Args:
            obstacles: List of obstacle point clouds

        Returns:
            List of (x, y) positions representing obstacle centers
        """
        obstacle_positions = []
        for obstacle_cloud in obstacles:
            if len(obstacle_cloud.points) > 0:
                # 计算障碍物中心点
                points = np.asarray(obstacle_cloud.points)
                center_x = np.mean(points[:, 0])
                center_y = np.mean(points[:, 1])
                obstacle_positions.append((center_x, center_y))

        return obstacle_positions

    def numpy_to_open3d(self, points_array: np.ndarray) -> o3d.geometry.PointCloud:
        """
        将numpy数组转换为Open3D点云

        Args:
            points_array: numpy数组格式的点云数据

        Returns:
            Open3D点云对象
        """
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points_array)
        return cloud
