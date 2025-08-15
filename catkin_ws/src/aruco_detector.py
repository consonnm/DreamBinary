#!/usr/bin/env python
import cv2
import cv2.aruco as aruco
import numpy as np
from logger_config import log
import math
import base64
from typing import Optional, Tuple, List
import time  # ✅ 确保这样导入，而不是 from datetime import time


class ArucoDetector:
    def __init__(self):
        # 相机内参
        self.image_width = 1080
        self.image_height = 720
        self.horizontal_fov = 2.0
        fx = (self.image_width / 2.0) / math.tan(self.horizontal_fov / 2.0)
        fy = fx
        cx = self.image_width / 2.0
        cy = self.image_height / 2.0
        
        self.camera_matrix = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
        self.dist_coeffs = np.array([0.0, 0.0, 0.0, 0.0, 0.0])
        self.aruco_size = 1
        
        # 相机外参 (相机相对于机器人的位置和姿态)
        # 从URDF文件: origin xyz="0.5 -0.04 0.57" rpy="0 0.314 0"
        self.camera_translation = np.array([0.5, -0.04, 0.57])  # 相机位置
        self.camera_pitch = 0.314  # 相机俯仰角 (弧度)
        
        # ✅ 新增：标记验证参数
        self.min_marker_area = 1000  # 最小标记面积（像素）
        self.max_marker_area = 900000  # 最大标记面积（像素）
        self.min_marker_side_length = 30  # 最小边长（像素）
        self.rectangle_tolerance = 0.6  # 矩形容差（0-1），越小越严格
        self.max_aspect_ratio = 5.0  # 最大长宽比（允许长方形，如3:1）
        self.min_aspect_ratio = 0.33  # 最小长宽比（如1:3）
        
        # ArUco字典类型 - 兼容新版本API
        self.dict_types = [
            (aruco.DICT_4X4_50, "DICT_4X4_50"),
            # (aruco.DICT_4X4_100, "DICT_4X4_100"),
            # (aruco.DICT_4X4_250, "DICT_4X4_250"),
            # (aruco.DICT_4X4_1000, "DICT_4X4_1000"),
            # (aruco.DICT_5X5_50, "DICT_5X5_50"),
            # (aruco.DICT_6X6_50, "DICT_6X6_50"),
            # (aruco.DICT_ARUCO_ORIGINAL, "DICT_ARUCO_ORIGINAL"),
        ]
        
        # 检测结果存储
        self.last_detection_result = None

    def _create_detector_parameters(self, param_type="default"):
        """
        创建检测参数，兼容新旧版本API
        """
        try:
            # 尝试新版本API (OpenCV 4.7+)
            params = aruco.DetectorParameters()
        except:
            try:
                # 尝试旧版本API
                params = aruco.DetectorParameters_create()
            except:
                # 如果都失败，使用更新的API
                params = cv2.aruco.DetectorParameters()
        
        if param_type == "default":
            # 默认参数
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 23
            params.minMarkerPerimeterRate = 0.01
            params.maxMarkerPerimeterRate = 8.0
        elif param_type == "loose":
            # 宽松参数
            params.adaptiveThreshWinSizeMin = 5
            params.adaptiveThreshWinSizeMax = 50
            params.minMarkerPerimeterRate = 0.005
            params.maxMarkerPerimeterRate = 10.0
            params.polygonalApproxAccuracyRate = 0.1
            params.minCornerDistanceRate = 0.01
        elif param_type == "ultra_loose":
            # 超宽松参数
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 100
            params.minMarkerPerimeterRate = 0.001
            params.maxMarkerPerimeterRate = 20.0
            params.polygonalApproxAccuracyRate = 0.2
            params.minCornerDistanceRate = 0.005
        
        return params

    def _get_aruco_dictionary(self, dict_id):
        """
        获取ArUco字典，兼容新旧版本API
        """
        try:
            # 尝试新版本API (OpenCV 4.7+)
            return aruco.getPredefinedDictionary(dict_id)
        except:
            try:
                # 尝试旧版本API
                return aruco.Dictionary_get(dict_id)
            except:
                # 最后尝试
                return cv2.aruco.getPredefinedDictionary(dict_id)

    def _detect_markers(self, image, aruco_dict, parameters):
        """
        检测ArUco标记，兼容新旧版本API
        """
        try:
            # 尝试新版本API
            detector = aruco.ArucoDetector(aruco_dict, parameters)
            corners, ids, rejected = detector.detectMarkers(image)
        except:
            try:
                # 尝试旧版本API
                corners, ids, rejected = aruco.detectMarkers(image, aruco_dict, parameters=parameters)
            except:
                # 最后尝试
                corners, ids, rejected = cv2.aruco.detectMarkers(image, aruco_dict, parameters=parameters)
        
        return corners, ids, rejected

    def _draw_detected_markers(self, image, corners, ids, color=(0, 255, 0)):
        """
        绘制检测到的标记，兼容新旧版本API
        """
        try:
            # 尝试新版本API
            aruco.drawDetectedMarkers(image, corners, ids, color)
        except:
            try:
                # 尝试旧版本API
                cv2.aruco.drawDetectedMarkers(image, corners, ids, color)
            except:
                # 手动绘制标记
                if corners is not None and ids is not None:
                    for i, corner in enumerate(corners):
                        # 绘制四边形轮廓
                        pts = corner[0].astype(int)
                        cv2.polylines(image, [pts], True, color, 2)
                        
                        # 绘制ID文字
                        center = tuple(map(int, pts.mean(axis=0)))
                        cv2.putText(image, str(ids[i][0]), center, 
                                   cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)

    def _draw_axis(self, image, camera_matrix, dist_coeffs, rvec, tvec, length):
        """
        绘制坐标轴，兼容新旧版本API
        """
        try:
            # 尝试新版本API
            cv2.aruco.drawAxis(image, camera_matrix, dist_coeffs, rvec, tvec, length)
        except:
            try:
                # 尝试旧版本API
                aruco.drawAxis(image, camera_matrix, dist_coeffs, rvec, tvec, length)
            except:
                # 手动绘制坐标轴
                axis_points = np.float32([[0,0,0], [length,0,0], [0,length,0], [0,0,-length]]).reshape(-1,3)
                img_points, _ = cv2.projectPoints(axis_points, rvec, tvec, camera_matrix, dist_coeffs)
                
                img_points = np.int32(img_points).reshape(-1,2)
                corner = tuple(img_points[0].ravel())
                
                # X轴 - 红色
                cv2.line(image, corner, tuple(img_points[1].ravel()), (0,0,255), 3)
                # Y轴 - 绿色  
                cv2.line(image, corner, tuple(img_points[2].ravel()), (0,255,0), 3)
                # Z轴 - 蓝色
                cv2.line(image, corner, tuple(img_points[3].ravel()), (255,0,0), 3)

    def _estimate_pose_single_markers(self, corners, marker_size, camera_matrix, dist_coeffs):
        """
        估计单个标记的姿态，兼容新旧版本API
        """
        try:
            # 尝试新版本API
            rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(corners, marker_size, camera_matrix, dist_coeffs)
        except:
            try:
                # 尝试旧版本API
                rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, marker_size, camera_matrix, dist_coeffs)
            except:
                # 手动计算姿态（简化版本）
                rvecs = []
                tvecs = []
                for corner in corners:
                    # 3D模型点（标记的四个角）
                    object_points = np.array([
                        [-marker_size/2, marker_size/2, 0],
                        [marker_size/2, marker_size/2, 0],
                        [marker_size/2, -marker_size/2, 0],
                        [-marker_size/2, -marker_size/2, 0]
                    ], dtype=np.float32)
                    
                    # 图像点
                    image_points = corner[0].astype(np.float32)
                    
                    # 求解PnP问题
                    success, rvec, tvec = cv2.solvePnP(object_points, image_points, camera_matrix, dist_coeffs)
                    if success:
                        rvecs.append(rvec)
                        tvecs.append(tvec)
                
                rvecs = np.array(rvecs) if rvecs else None
                tvecs = np.array(tvecs) if tvecs else None
        
        return rvecs, tvecs, None

    def validate_marker_geometry(self, corner: np.ndarray) -> Tuple[bool, dict]:
        """
        验证ArUco标记的几何形状和大小
        
        Args:
            corner: 单个标记的四个角点坐标 shape: (1, 4, 2)
            
        Returns:
            tuple: (是否有效, 验证信息字典)
        """
        # 提取四个角点
        points = corner[0]  # shape: (4, 2)
        
        validation_info = {
            'area': 0,
            'perimeter': 0,
            'side_lengths': [],
            'aspect_ratio': 0,
            'is_rectangle': False,
            'rectangularity_score': 0,
            'reasons': []
        }
        
        # 1. 计算面积
        area = cv2.contourArea(points)
        validation_info['area'] = area
        
        # 检查面积
        if area < self.min_marker_area:
            validation_info['reasons'].append(f"面积过小: {area:.1f} < {self.min_marker_area}")
        elif area > self.max_marker_area:
            validation_info['reasons'].append(f"面积过大: {area:.1f} > {self.max_marker_area}")
        
        # 2. 计算周长和边长
        perimeter = cv2.arcLength(points, True)
        validation_info['perimeter'] = perimeter
        
        # 计算四条边的长度
        side_lengths = []
        for i in range(4):
            p1 = points[i]
            p2 = points[(i + 1) % 4]
            length = np.linalg.norm(p2 - p1)
            side_lengths.append(length)
        
        validation_info['side_lengths'] = side_lengths
        min_side = min(side_lengths)
        max_side = max(side_lengths)
        
        # 检查最小边长
        if min_side < self.min_marker_side_length:
            validation_info['reasons'].append(f"边长过短: {min_side:.1f} < {self.min_marker_side_length}")
        
        # 3. 检查长宽比（允许长方形）
        aspect_ratio = max_side / min_side if min_side > 0 else float('inf')
        validation_info['aspect_ratio'] = aspect_ratio
        
        if aspect_ratio > self.max_aspect_ratio:
            validation_info['reasons'].append(f"长宽比过大: {aspect_ratio:.2f} > {self.max_aspect_ratio:.2f}")
        elif aspect_ratio < self.min_aspect_ratio:
            validation_info['reasons'].append(f"长宽比过小: {aspect_ratio:.2f} < {self.min_aspect_ratio:.2f}")
        
        # 4. 检查矩形度（所有内角应该接近90度）
        angles = []
        for i in range(4):
            p1 = points[(i - 1) % 4]
            p2 = points[i]
            p3 = points[(i + 1) % 4]
            
            # 计算向量
            v1 = p1 - p2
            v2 = p3 - p2
            
            # 计算角度
            cos_angle = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2))
            cos_angle = np.clip(cos_angle, -1, 1)  # 防止数值误差
            angle = math.degrees(math.acos(abs(cos_angle)))
            angles.append(angle)
        
        # 计算角度偏离90度的程度
        angle_deviations = [abs(90 - angle) for angle in angles]
        max_deviation = max(angle_deviations)
        avg_deviation = sum(angle_deviations) / 4
        
        # 矩形度评分 (0-1, 1表示完美矩形)
        rectangularity_score = 1 - (avg_deviation / 90)
        validation_info['rectangularity_score'] = rectangularity_score
        validation_info['angles'] = angles
        validation_info['max_angle_deviation'] = max_deviation
        
        # 检查是否为矩形
        is_rectangle = max_deviation < (90 * self.rectangle_tolerance)
        validation_info['is_rectangle'] = is_rectangle
        
        if not is_rectangle:
            validation_info['reasons'].append(f"形状不够矩形: 最大角度偏差 {max_deviation:.1f}° > {90 * self.rectangle_tolerance:.1f}°")
        
        # 5. 综合判断
        is_valid = (
            self.min_marker_area <= area <= self.max_marker_area and
            min_side >= self.min_marker_side_length and
            self.min_aspect_ratio <= aspect_ratio <= self.max_aspect_ratio and
            is_rectangle
        )
        
        return is_valid, validation_info

    def filter_valid_markers(self, corners: List[np.ndarray], ids: np.ndarray) -> Tuple[List[np.ndarray], np.ndarray, List[dict]]:
        """
        过滤出符合条件的标记
        
        Args:
            corners: 检测到的所有角点
            ids: 检测到的所有ID
            
        Returns:
            tuple: (有效角点列表, 有效ID数组, 验证信息列表)
        """
        if corners is None or ids is None:
            return [], np.array([]), []
        
        valid_corners = []
        valid_ids = []
        validation_results = []
        
        for i, (corner, marker_id) in enumerate(zip(corners, ids)):
            is_valid, validation_info = self.validate_marker_geometry(corner)
            validation_info['id'] = marker_id[0]
            validation_info['original_index'] = i
            validation_results.append(validation_info)
            
            if is_valid:
                valid_corners.append(corner)
                valid_ids.append(marker_id)
                # log(f"✓ Marker ID {marker_id[0]} 通过验证 - 面积: {validation_info['area']:.1f}, 矩形度: {validation_info['rectangularity_score']:.3f}")
            else:
                reasons_str = "; ".join(validation_info['reasons'])
                # log(f"✗ Marker ID {marker_id[0]} 未通过验证 - {reasons_str}")
        
        valid_ids_array = np.array(valid_ids) if valid_ids else np.array([]).reshape(0, 1)
        
        return valid_corners, valid_ids_array, validation_results
    
    def detect_aruco_from_image(self, base64_image: Optional[str] = None):
        """
        检测图像中的ArUco标记
        """
        # 获取图像
        if base64_image:
            if ',' in base64_image:
                base64_image = base64_image.split(',')[1]
            image_data = base64.b64decode(base64_image)
            nparr = np.frombuffer(image_data, np.uint8)
            frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        else:
            image_path = input("请输入图片路径: ")
            frame = cv2.imread(image_path)
        
        # 转换为灰度图像
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # 多种图像预处理方法
        processed_images = []
        
        # 原始灰度图
        processed_images.append(("原始灰度", gray))
        
        # 直方图均衡化
        equalized = cv2.equalizeHist(gray)
        processed_images.append(("直方图均衡", equalized))
        
        # 高斯模糊 + 锐化
        blurred = cv2.GaussianBlur(gray, (3, 3), 0)
        kernel = np.array([[-1, -1, -1], [-1, 9, -1], [-1, -1, -1]])
        sharpened = cv2.filter2D(blurred, -1, kernel)
        processed_images.append(("锐化", sharpened))
        
        # CLAHE (对比度限制自适应直方图均衡)
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        clahe_img = clahe.apply(gray)
        processed_images.append(("CLAHE", clahe_img))
        
        # 形态学操作
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        morph = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, kernel)
        processed_images.append(("形态学", morph))
        
        # 更激进的检测参数
        params_sets = [
            ("默认", "default"),
            ("宽松", "loose"),
            ("超宽松", "ultra_loose")
        ]
        
        detected = False
        all_validation_results = []
        
        # 尝试所有组合检测
        for dict_id, dict_name in self.dict_types:
            if detected:
                break
                
            aruco_dict = self._get_aruco_dictionary(dict_id)
            
            for img_name, processed_img in processed_images:
                if detected:
                    break
                    
                for param_name, param_type in params_sets:
                    # log(f"尝试: {dict_name} + {img_name} + {param_name}参数")
                    
                    params = self._create_detector_parameters(param_type)
                    corners, ids, _ = self._detect_markers(processed_img, aruco_dict, params)
                    
                    if ids is not None and len(ids) > 0:
                        # 验证标记几何形状和大小
                        valid_corners, valid_ids, validation_results = self.filter_valid_markers(corners, ids)
                        all_validation_results.extend(validation_results)
                        
                        # 绘制所有检测到的标记（包括无效的，用不同颜色区分）
                        for i, (corner, marker_id) in enumerate(zip(corners, ids)):
                            validation_info = next((v for v in validation_results if v['original_index'] == i), None)
                            if validation_info and len([c for c in valid_corners if np.array_equal(c, corner)]) > 0:
                                # 有效标记 - 绿色
                                self._draw_detected_markers(frame, [corner], np.array([marker_id]), (0, 255, 0))
                            else:
                                # 无效标记 - 红色
                                self._draw_detected_markers(frame, [corner], np.array([marker_id]), (0, 0, 255))
                        
                        if len(valid_ids) > 0:
                            # log(f"成功! 使用 {dict_name} + {img_name} + {param_name} 检测到有效Aruco标记, ID: {valid_ids.flatten()}")
                            detected = True
                            
                            # 只对有效标记进行姿态估计
                            if len(valid_corners) > 0:
                                rvecs, tvecs, _ = self._estimate_pose_single_markers(
                                    valid_corners, self.aruco_size, self.camera_matrix, self.dist_coeffs
                                )
                                
                                # 绘制坐标轴（只对有效标记）
                                if rvecs is not None and tvecs is not None:
                                    for i in range(len(valid_ids)):
                                        self._draw_axis(frame, self.camera_matrix, self.dist_coeffs, 
                                                       rvecs[i], tvecs[i], self.aruco_size)
                                        print(f"Valid Marker {valid_ids[i][0]} - 位置: {tvecs[i].flatten()}, 旋转: {rvecs[i].flatten()}")
                            else:
                                rvecs, tvecs = None, None
                            
                            self.last_detection_result = {
                                'rvecs': rvecs,
                                'tvecs': tvecs,
                                'status': 'true',
                            }
                            break
        
        # 保存结果图像
        cv2.imwrite(f'/user_log/aruco_{time.time()}.jpg', frame)
        # cv2.imwrite(f'/Users/consonnm/Documents/Drone/logs/aruco_{time.time()}.jpg', frame)

        # ✅ 修复：处理检测失败的情况
        if detected:
            return self.last_detection_result
        else:
            # 创建失败结果字典，而不是修改None
            self.last_detection_result = {
                'rvecs': None,
                'tvecs': None,
                'status': 'false',
            }
            return self.last_detection_result
    
    def calculate_aruco_position(self, state, tvec, rvec):
        """计算Aruco标记在机器人坐标系中的位置"""
        # tvec是相对于摄像头的位置 (x, y, z)
        # 需要转换到机器人坐标系

        # 摄像头坐标系: x-右, y-下, z-前
        # 机器人坐标系: x-前, y-左, z-上

        camera_x, camera_y, camera_z = tvec.flatten()

        # 创建相机坐标系中的位置向量
        np.array([camera_x, camera_y, camera_z])

        # 考虑相机的俯仰角进行坐标变换
        cos_pitch = math.cos(self.camera_pitch)
        sin_pitch = math.sin(self.camera_pitch)

        # 旋转矩阵 (绕Y轴旋转俯仰角)
        # 同时进行坐标系转换：摄像头坐标系到机器人坐标系
        # 摄像头z轴(前) -> 机器人x轴(前)
        # 摄像头x轴(右) -> 机器人y轴(左)，取负号
        # 摄像头y轴(下) -> 机器人z轴(上)，取负号

        robot_relative_x = camera_z * cos_pitch + camera_y * sin_pitch
        robot_relative_y = -camera_x  # 摄像头的x轴对应机器人的y轴(左)，取负号
        robot_relative_z = -camera_z * sin_pitch + camera_y * cos_pitch

        # 加上相机相对于机器人的位置偏移
        robot_relative_x += self.camera_translation[0]
        robot_relative_y += self.camera_translation[1]
        robot_relative_z += self.camera_translation[2]

        # 考虑机器人的朝向，转换到世界坐标系
        cos_yaw = math.cos(state.yaw)
        sin_yaw = math.sin(state.yaw)

        world_x = state.x + robot_relative_x * cos_yaw - robot_relative_y * sin_yaw
        world_y = state.y + robot_relative_x * sin_yaw + robot_relative_y * cos_yaw
        world_z = state.z + robot_relative_z

        self.aruco_position = np.array([world_x, world_y, world_z])
        self.aruco_detected = True
        log(f"Aruco标记位置 (世界坐标): {self.aruco_position}")
        log(f"相对机器人距离: {math.sqrt(robot_relative_x**2 + robot_relative_y**2):.2f}m")
        return self.aruco_position



if __name__ == "__main__":
    # 创建检测器实例
    detector = ArucoDetector()

    # 从文件路径检测
    result = detector.detect_aruco_from_image()
    
    if result['status'] == 'true':
        print("\n检测成功!")
    else:
        print("\n检测失败或没有有效标记!")