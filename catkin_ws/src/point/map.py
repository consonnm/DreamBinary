import math

import cv2
import numpy as np
import rospy
from entity import Robot
from state import State
from logger_config import log


class Map:
    """
    Map class for mapping the world to a 2D grid
    """

    def __init__(self):
        self.map_resolution = rospy.get_param("~map_resolution", 0.1)  # 提高精度到0.1米/像素
        self.map_size = rospy.get_param("~map_size", 1000)
        self.map_center = self.map_size // 2

        # 摄像头参数
        self.camera_fov_horizontal = 114.6
        self.camera_range = 5.0
        self.camera_height = 0.57

        # Frontier相关
        self.frontiers = []
        # 初始化地图， camera
        self.visited_map = np.zeros((self.map_size, self.map_size), dtype=np.uint8)
        # 可行区域地图: 0=可行, 1=障碍物, 默认都可行， pointcloud
        self.occupancy_map = np.zeros((self.map_size, self.map_size), dtype=np.uint8)

    def update(self, state: State = None):
        """更新地图和frontiers"""
        self._update_visited_map(state)
        self._update_occupancy_map(state)
        self._update_frontiers()
        # 调用可视化函数以便调试
        # self.visualize_map()

    def _update_visited_map(self, state: State):
        """更新访问地图，模拟摄像头视野"""

        robot_map_x, robot_map_y = self.world_to_map(state.position)

        if not (0 <= robot_map_x < self.map_size and 0 <= robot_map_y < self.map_size):
            return

        fov_rad = math.radians(self.camera_fov_horizontal)
        camera_range_pixels = int(self.camera_range / self.map_resolution)

        # 根据分辨率调整角度步长，保持合适的覆盖密度
        angle_step = 0.02  # 减小角度步长提高精度
        for angle_offset in np.arange(-fov_rad / 2, fov_rad / 2, angle_step):
            current_angle = state.yaw + angle_offset

            # 使用更精细的射线追踪
            for distance in range(1, camera_range_pixels + 1):
                end_x = robot_map_x + int(round(distance * math.cos(current_angle)))
                end_y = robot_map_y + int(round(distance * math.sin(current_angle)))

                if not (0 <= end_x < self.map_size and 0 <= end_y < self.map_size):
                    break

                self.visited_map[end_y, end_x] = 1

    def _update_occupancy_map(self, state: State):
        """根据点云数据更新可行性地图"""

        points = state.world_points
        if points is None or len(points) == 0:
            return  
        robot_z = state.position[2]

        # 机器人高度范围
        robot_height_min = robot_z - Robot.safe_distance
        robot_height_max = robot_z + Robot.safe_distance + Robot.height

        # # 添加调试信息
        # if len(points) > 0:
        #     sample_point = points[0]
        #     sample_x, sample_y, sample_z = sample_point
        #     sample_map_x, sample_map_y = self.world_to_map([sample_x, sample_y])
        #     log("Debug: world_point=({:.2f},{:.2f},{:.2f}) -> map=({},{}) center={}".format(
        #         sample_x, sample_y, sample_z, sample_map_x, sample_map_y, self.map_center))

        for point in points:
            x, y, z = point
            map_x, map_y = self.world_to_map([x, y])

            if not (0 <= map_x < self.map_size and 0 <= map_y < self.map_size):
                continue

            # 0: 可行, 1: 障碍物
            if robot_height_min <= z <= robot_height_max:
                self.occupancy_map[map_y, map_x] = 1  # 在机器人高度范围内的点是障碍物
            # 注意：不在高度范围内的点保持原状，避免覆盖已检测到的障碍物

    def _update_frontiers(self):
        """生成frontiers"""

        unknown_mask = self.visited_map == 0
        visited_mask = self.visited_map == 1
        kernel = np.ones((3, 3), np.uint8)
        visited_dilated = cv2.dilate(visited_mask.astype(np.uint8), kernel, iterations=1)

        frontier_mask = unknown_mask & (visited_dilated == 1)

        frontiers = []
        indices = np.argwhere(frontier_mask)
        for y, x in indices:
            world_x, world_y = self.map_to_world((x, y))
            frontiers.append({"position": np.array([world_x, world_y, 0.0]), "pixel": (x, y)})

        self.frontiers = frontiers

    def get_visited_points(self):
        """获取所有已访问的点的世界坐标"""
        points = []
        visited_indices = np.where(self.visited_map == 1)

        for y, x in zip(visited_indices[0], visited_indices[1]):
            world_x, world_y = self.map_to_world((x, y))
            points.append([world_x, world_y, 0.0])

        return points

    def is_free(self, world_pos):
        """检查世界坐标位置是否可行"""
        map_x, map_y = self.world_to_map(world_pos)
        if not (0 <= map_x < self.map_size and 0 <= map_y < self.map_size):
            return False
        return self.occupancy_map[map_y, map_x] == 0

    def is_obstacle(self, world_pos):
        """检查世界坐标位置是否是障碍物"""
        map_x, map_y = self.world_to_map(world_pos)
        if not (0 <= map_x < self.map_size and 0 <= map_y < self.map_size):
            return True  # 地图外视为障碍物
        return self.occupancy_map[map_y, map_x] == 1

    def get_free_space_points(self):
        """获取所有可行区域的世界坐标"""
        points = []
        free_indices = np.where(self.occupancy_map == 0)

        for y, x in zip(free_indices[0], free_indices[1]):
            world_x, world_y = self.map_to_world((x, y))
            points.append([world_x, world_y, 0.0])

        return points

    def world_to_map(self, world_pos):
        """将世界坐标转换为地图坐标"""
        map_x = int(round(world_pos[0] / self.map_resolution) + self.map_center)
        map_y = int(round(world_pos[1] / self.map_resolution) + self.map_center)
        return map_x, map_y

    def map_to_world(self, map_pos):
        """将地图坐标转换为世界坐标"""
        world_x = (map_pos[0] - self.map_center) * self.map_resolution
        world_y = (map_pos[1] - self.map_center) * self.map_resolution
        return world_x, world_y

    def has_target_nearby(self, state: State, detection_range=2.0, detection_angle=60, min_cluster_size=2, max_cluster_size=50):
        """
        检测小车正前方扇形范围内是否有障碍物聚集(树、垃圾桶等)
        
        Args:
            state: 当前状态，包含位置和朝向
            detection_range: 检测范围(米) - 默认2.0m
            detection_angle: 检测角度(度) - 默认90度 (左右各45度)
            min_cluster_size: 最小聚集大小(像素点数)
            max_cluster_size: 最大聚集大小(像素点数)，避免检测到大型障碍
        
        Returns:
            bool: 检测范围内是否有合适的目标聚集
        """
        log("Checking for target nearby within {}m range, {}° sector".format(detection_range, detection_angle))
        
        # 转换为像素单位和弧度
        range_pixels = int(detection_range / self.map_resolution)
        angle_rad = math.radians(detection_angle)
        
        # 创建occupancy_map的副本用于可视化
        detection_visual_map = self.occupancy_map.copy()
        
        # 收集扇形范围内的所有障碍物点和检测区域点
        obstacle_points = []
        detection_area_points = []
        
        robot_map_x, robot_map_y = self.world_to_map(state.position)
        
        # 遍历扇形区域内的所有像素点
        for distance in range(1, range_pixels + 1):
            # 计算当前距离圆弧上的角度范围
            for angle_offset in np.arange(-angle_rad/2, angle_rad/2, 0.02):
                current_angle = state.yaw + angle_offset
                
                check_x = robot_map_x + int(round(distance * math.cos(current_angle)))
                check_y = robot_map_y + int(round(distance * math.sin(current_angle)))
                
                if not (0 <= check_x < self.map_size and 0 <= check_y < self.map_size):
                    continue
                
                # 标记检测区域 (值为2表示检测区域)
                if detection_visual_map[check_y, check_x] == 0:  # 只在空白区域标记
                    detection_visual_map[check_y, check_x] = 2
                    detection_area_points.append((check_x, check_y))
                
                if self.occupancy_map[check_y, check_x] == 1:
                    obstacle_points.append((check_x, check_y))
        
        # log("Total obstacle points in rectangle area: {}".format(len(obstacle_points)))
        
        if len(obstacle_points) < min_cluster_size:
            # log("No sufficient obstacle points found: {} (need >= {})".format(len(obstacle_points), min_cluster_size))
            return False
        
        # 检测障碍物聚集
        clusters = self._find_obstacle_clusters(obstacle_points, cluster_radius=int(0.5 / self.map_resolution))
        
        if not clusters:
            # log("No clusters found")
            return False
        
        # 检查是否有合适大小的聚集
        valid_clusters = [cluster for cluster in clusters 
                         if min_cluster_size <= len(cluster) <= max_cluster_size]
        
        # 保存检测区域可视化地图（无论是否检测到目标）
        has_target = len(valid_clusters) > 0
        
        from debug import save_image
        # 将检测区域标记为更亮的颜色以便可视化
        # 0=空白区域(黑色), 1=障碍物(白色), 2=检测区域(灰色)
        visual_map_scaled = np.zeros_like(detection_visual_map, dtype=np.uint8)
        visual_map_scaled[detection_visual_map == 0] = 0    # 空白区域 - 黑色
        visual_map_scaled[detection_visual_map == 1] = 255  # 障碍物 - 白色  
        visual_map_scaled[detection_visual_map == 2] = 127  # 检测区域 - 灰色
        
        # 为有效聚集添加特殊标记（值为3，显示为最亮）
        if has_target and valid_clusters:
            for cluster in valid_clusters:
                for point_x, point_y in cluster:
                    if 0 <= point_x < self.map_size and 0 <= point_y < self.map_size:
                        visual_map_scaled[point_y, point_x] = 255  # 最亮的白色
        
        save_image(np.flipud(visual_map_scaled), "detection_area_map")
        
        # 创建带有机器人位置标记的详细可视化
        detailed_visual_map = visual_map_scaled.copy()
        robot_map_x, robot_map_y = self.world_to_map(state.position)
        
        # 标记机器人位置（红色圆圈）
        if 0 <= robot_map_x < self.map_size and 0 <= robot_map_y < self.map_size:
            # 绘制一个小圆圈表示机器人位置
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    if dx*dx + dy*dy <= 4:  # 圆形半径为2像素
                        px, py = robot_map_x + dx, robot_map_y + dy
                        if 0 <= px < self.map_size and 0 <= py < self.map_size:
                            detailed_visual_map[py, px] = 200  # 标记为红色
        
        # 标记机器人朝向（绘制一条短线）
        line_length = 10  # 像素
        
        # 简单的线段绘制
        for i in range(line_length):
            dx = int(robot_map_x + i * math.cos(state.yaw))
            dy = int(robot_map_y + i * math.sin(state.yaw))
            if 0 <= dx < self.map_size and 0 <= dy < self.map_size:
                detailed_visual_map[dy, dx] = 180  # 朝向线
        
        save_image(np.flipud(detailed_visual_map), "detection_area_with_robot")
        
        log("Sector detection area: {}m range, {}° angle, {} obstacle points, {} valid clusters, result: {}".format(
            detection_range, detection_angle, len(obstacle_points), len(valid_clusters) if valid_clusters else 0, has_target))
        log("Robot position: ({:.2f}, {:.2f}) -> map ({}, {}), yaw: {:.2f} rad".format(
            state.position[0], state.position[1], robot_map_x, robot_map_y, state.yaw))
        
        return has_target
    
    def _find_obstacle_clusters(self, obstacle_points, cluster_radius=5):
        """
        使用简单的距离聚类找到障碍物聚集
        
        Args:
            obstacle_points: 障碍物点列表 [(x, y), ...]
            cluster_radius: 聚集半径(像素)
        
        Returns:
            list: 聚集列表，每个聚集是点的列表
        """
        if not obstacle_points:
            return []
        
        points = np.array(obstacle_points)
        clusters = []
        visited = set()
        
        for i, _ in enumerate(points):
            if i in visited:
                continue
                
            # 开始新聚集
            cluster = [i]
            visited.add(i)
            
            # 广度优先搜索相邻点
            queue = [i]
            while queue:
                current_idx = queue.pop(0)
                current_point = points[current_idx]
                
                # 找到所有在聚集半径内的点
                for j, other_point in enumerate(points):
                    if j not in visited:
                        distance = np.linalg.norm(current_point - other_point)
                        if distance <= cluster_radius:
                            cluster.append(j)
                            visited.add(j)
                            queue.append(j)
            
            # 将索引转换为实际点坐标
            cluster_points = [obstacle_points[idx] for idx in cluster]
            clusters.append(cluster_points)
        
        return clusters

    def visualize_map(self):
        # save image
        from debug import save_image

        # 垂直翻转地图以匹配世界坐标系
        # save_image(np.flipud(self.visited_map * 255), "visited_map")
        save_image(np.flipud(self.occupancy_map * 255), "occupancy_map")
