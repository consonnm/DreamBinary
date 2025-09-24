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
        
        # ✅ 新增：标记验证参数（仅面积过滤）- 针对远距离标记优化
        self.min_marker_area = 60   # 最小标记面积（像素）- 为检测70像素的真正标记而降低
        self.max_marker_area = 200000  # 最大标记面积（像素）
        
        # ✅ 连续检测验证参数
        self.position_tolerance = 0.5  # 位置容错范围（米）
        self.previous_position = None  # 存储前一次检测的世界坐标位置 [x, y]
        self.detection_count = 0  # 检测次数计数
        self.require_consecutive = 2  # 需要连续检测到的次数
        self.debug_mode = True  # 本地调试模式，跳过连续检测
        
        # ArUco字典类型 - 优先使用检测到ID=0的字典
        self.dict_types = [
            (aruco.DICT_ARUCO_ORIGINAL, "DICT_ARUCO_ORIGINAL"),  # 优先：检测到了ID=0
            (aruco.DICT_4X4_50, "DICT_4X4_50"),
            (aruco.DICT_4X4_100, "DICT_4X4_100"),
            # 暂时禁用其他字典减少误检
            # (aruco.DICT_4X4_250, "DICT_4X4_250"),
            # (aruco.DICT_5X5_50, "DICT_5X5_50"),
            # (aruco.DICT_6X6_50, "DICT_6X6_50"),
        ]
        
        # 检测结果存储
        self.last_detection_result = None

    def _create_detector_parameters(self, param_type="default"):
        """
        创建检测参数（新版本API）- 针对远距离和倾斜标记优化
        """
        params = aruco.DetectorParameters()
        
        if param_type == "default":
            # 默认参数 - 针对远距离优化
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 23
            params.minMarkerPerimeterRate = 0.005  # 降低以检测更小的远距离标记
            params.maxMarkerPerimeterRate = 12.0   # 增加以处理倾斜标记
            params.polygonalApproxAccuracyRate = 0.05
            params.minCornerDistanceRate = 0.005
        elif param_type == "loose":
            # 宽松参数 - 进一步优化远距离检测
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 50
            params.minMarkerPerimeterRate = 0.003   # 更低的阈值
            params.maxMarkerPerimeterRate = 15.0    # 更高的上限
            params.polygonalApproxAccuracyRate = 0.08
            params.minCornerDistanceRate = 0.003
            params.minDistanceToBorder = 0  # 允许边缘检测
        elif param_type == "ultra_loose":
            # 超宽松参数 - 最激进的设置
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 100
            params.minMarkerPerimeterRate = 0.001   # 最低阈值
            params.maxMarkerPerimeterRate = 25.0    # 最高上限
            params.polygonalApproxAccuracyRate = 0.15
            params.minCornerDistanceRate = 0.001
            params.minDistanceToBorder = 0
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX  # 亚像素角点精化
        
        return params

    def _get_aruco_dictionary(self, dict_id):
        """
        获取ArUco字典（新版本API）
        """
        return aruco.getPredefinedDictionary(dict_id)

    def _detect_markers(self, image, aruco_dict, parameters):
        """
        检测ArUco标记（新版本API）
        """
        detector = aruco.ArucoDetector(aruco_dict, parameters)
        corners, ids, rejected = detector.detectMarkers(image)
        return corners, ids, rejected

    def _draw_detected_markers(self, image, corners, ids, color=(0, 255, 0)):
        """
        绘制检测到的标记（新版本API）
        """
        aruco.drawDetectedMarkers(image, corners, ids, color)

    def _draw_axis(self, image, camera_matrix, dist_coeffs, rvec, tvec, length):
        """
        绘制坐标轴（新版本API）
        """
        try:
            # 尝试新版API
            cv2.aruco.drawAxis(image, camera_matrix, dist_coeffs, rvec, tvec, length)
        except AttributeError:
            # 使用drawFrameAxes替代
            cv2.drawFrameAxes(image, camera_matrix, dist_coeffs, rvec, tvec, length)

    def _estimate_pose_single_markers(self, corners, marker_size, camera_matrix, dist_coeffs):
        """
        估计单个标记的姿态（新版本API）
        """
        rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(corners, marker_size, camera_matrix, dist_coeffs)
        return rvecs, tvecs, None

    def validate_marker_geometry(self, corner: np.ndarray) -> Tuple[bool, dict]:
        """
        验证ArUco标记的几何形状和大小（仅面积过滤）
        
        Args:
            corner: 单个标记的四个角点坐标 shape: (1, 4, 2)
            
        Returns:
            tuple: (是否有效, 验证信息字典)
        """
        # 提取四个角点
        points = corner[0]  # shape: (4, 2)
        
        validation_info = {
            'area': 0,
            'reasons': []
        }
        
        # 计算面积
        area = cv2.contourArea(points)
        validation_info['area'] = area
        
        # 仅检查面积范围
        is_valid = self.min_marker_area <= area <= self.max_marker_area
        
        if area < self.min_marker_area:
            validation_info['reasons'].append(f"面积过小: {area:.1f} < {self.min_marker_area}")
        elif area > self.max_marker_area:
            validation_info['reasons'].append(f"面积过大: {area:.1f} > {self.max_marker_area}")
        
        return is_valid, validation_info

    def validate_consecutive_detection(self, world_position: np.ndarray) -> bool:
        """
        验证连续检测一致性（使用世界坐标系位置）
        
        Args:
            world_position: 世界坐标系位置 [x, y, z]
            
        Returns:
            bool: 是否达到连续检测要求
        """
        current_xy = world_position[:2]  # 只取x,y坐标
        
        if self.previous_position is None:
            # 第一次检测，记录位置
            self.previous_position = current_xy.copy()
            self.detection_count = 1
            log(f"ArUco标记第{self.detection_count}次检测，世界坐标: [{current_xy[0]:.2f}, {current_xy[1]:.2f}]")
            return False
        
        # 计算与上次检测的距离
        distance = np.linalg.norm(current_xy - self.previous_position)
        
        if distance <= self.position_tolerance:
            # 位置一致，增加计数
            self.detection_count += 1
            log(f"✓ ArUco标记第{self.detection_count}次检测确认，距离差: {distance:.3f}m")
            
            # 检查是否达到连续检测要求
            if self.detection_count >= self.require_consecutive:
                log(f"🎯 ArUco标记连续检测{self.require_consecutive}次确认！")
                return True
        else:
            # 位置不一致，重置计数和位置
            log(f"✗ ArUco标记位置不一致，距离差: {distance:.3f}m > {self.position_tolerance}m，重置计数")
            self.previous_position = current_xy.copy()
            self.detection_count = 1
        
        return False

    def filter_valid_markers(self, corners: List[np.ndarray], ids: np.ndarray) -> Tuple[List[np.ndarray], np.ndarray, List[dict]]:
        """
        过滤出符合条件的标记 - 仅保留ID为0的标记
        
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
            # ✅ 新增：仅保留ID为0的标记
            if marker_id[0] != 0:
                log(f"✗ Marker ID {marker_id[0]} 不是目标ID (仅保留ID=0)")
                continue
            
            is_valid, validation_info = self.validate_marker_geometry(corner)
            validation_info['id'] = marker_id[0]
            validation_info['original_index'] = i
            validation_results.append(validation_info)
            
            if is_valid:
                valid_corners.append(corner)
                valid_ids.append(marker_id)
                log(f"✓ Marker ID {marker_id[0]} 通过验证 - 面积: {validation_info['area']:.1f}")
            else:
                reasons_str = "; ".join(validation_info['reasons'])
                log(f"✗ Marker ID {marker_id[0]} 未通过验证 - {reasons_str}")
        
        valid_ids_array = np.array(valid_ids) if valid_ids else np.array([]).reshape(0, 1)
        
        return valid_corners, valid_ids_array, validation_results
    
    def detect_aruco_from_image(self, base64_image: Optional[str] = None, state=None):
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
        
        # 精简的图像预处理方法 - 优先使用效果好的方法
        processed_images = []
        
        # 直方图均衡化 - 对ID=0标记效果好
        equalized = cv2.equalizeHist(gray)
        processed_images.append(("直方图均衡", equalized))
        
        # 原始灰度图
        processed_images.append(("原始灰度", gray))
        
        # CLAHE - 仅使用一种效果好的设置
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        clahe_img = clahe.apply(gray)
        processed_images.append(("CLAHE", clahe_img))
        
        # Gamma校正 - 针对暗环境，增加更多变化
        gamma_values = [0.5, 0.7, 1.3, 1.8, 2.2]
        for gamma in gamma_values:
            gamma_corrected = np.power(gray/255.0, gamma) * 255
            gamma_corrected = np.clip(gamma_corrected, 0, 255).astype(np.uint8)
            processed_images.append((f"Gamma{gamma}", gamma_corrected))
        
        # 高斯模糊 + 锐化 - 多种核大小
        for blur_size in [(3, 3), (5, 5)]:
            blurred = cv2.GaussianBlur(gray, blur_size, 0)
            kernel = np.array([[-1, -1, -1], [-1, 9, -1], [-1, -1, -1]])
            sharpened = cv2.filter2D(blurred, -1, kernel)
            processed_images.append((f"锐化{blur_size[0]}x{blur_size[1]}", sharpened))
        
        # 边缘增强 - 多种强度
        kernel_strong = np.array([[-1, -1, -1], [-1, 12, -1], [-1, -1, -1]])
        enhanced_strong = cv2.filter2D(gray, -1, kernel_strong)
        processed_images.append(("强边缘增强", enhanced_strong))
        
        # 形态学操作 - 开运算和闭运算
        kernel_small = cv2.getStructuringElement(cv2.MORPH_RECT, (2, 2))
        
        morph_close = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, kernel_small)
        processed_images.append(("形态学闭运算", morph_close))
        
        morph_open = cv2.morphologyEx(gray, cv2.MORPH_OPEN, kernel_small)
        processed_images.append(("形态学开运算", morph_open))
        
        # 双边滤波 - 多种参数
        bilateral1 = cv2.bilateralFilter(gray, 7, 50, 50)
        processed_images.append(("双边滤波1", bilateral1))
        
        bilateral2 = cv2.bilateralFilter(gray, 11, 100, 100)
        processed_images.append(("双边滤波2", bilateral2))
        
        # 自适应阈值后反转
        adaptive_thresh = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 11, 2)
        processed_images.append(("自适应阈值", adaptive_thresh))

        # 更精准的检测参数 - 优先使用默认和宽松参数减少误检
        params_sets = [
            ("默认", "default"),
            ("宽松", "loose"),
            # ("超宽松", "ultra_loose")  # 暂时禁用超宽松参数减少误检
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
                    
                    params = self._create_detector_parameters(param_type)
                    corners, ids, _ = self._detect_markers(processed_img, aruco_dict, params)
                    
                    if ids is not None and len(ids) > 0:
                        print(f"检测到 {len(ids)} 个标记，使用 {dict_name} + {img_name} + {param_name}")
                        
                        # 验证标记几何形状和大小
                        valid_corners, valid_ids, validation_results = self.filter_valid_markers(corners, ids)
                        all_validation_results.extend(validation_results)
                        
                        # 绘制所有检测到的标记（包括无效的，用不同颜色区分）
                        for i, (corner, marker_id) in enumerate(zip(corners, ids)):
                            validation_info = next((v for v in validation_results if v['original_index'] == i), None)
                            if validation_info and len([c for c in valid_corners if np.array_equal(c, corner)]) > 0:
                                # 有效标记 - 绿色
                                self._draw_detected_markers(frame, [corner], np.array([marker_id]), (0, 255, 0))
                                print(f"✓ 有效标记 ID {marker_id[0]} - 面积: {validation_info['area']:.1f}")
                            else:
                                # 无效标记 - 红色
                                self._draw_detected_markers(frame, [corner], np.array([marker_id]), (0, 0, 255))
                                if validation_info:
                                    print(f"✗ 无效标记 ID {marker_id[0]} - 面积: {validation_info['area']:.1f}, 原因: {validation_info['reasons']}")
                                else:
                                    print(f"✗ 无效标记 ID {marker_id[0]} - 未通过ID过滤")
                        
                        if len(valid_ids) > 0:
                            # 只对有效标记进行姿态估计
                            rvecs, tvecs, _ = self._estimate_pose_single_markers(
                                valid_corners, self.aruco_size, self.camera_matrix, self.dist_coeffs
                            )
                            
                            # 进行连续检测验证（本地调试模式跳过）
                            confirmed_markers = []
                            confirmed_rvecs = []
                            confirmed_tvecs = []
                            
                            if rvecs is not None and tvecs is not None:
                                if self.debug_mode:
                                    # ✅ 本地调试模式：直接接受所有有效标记，不进行连续检测
                                    log("🔧 本地调试模式：跳过连续检测验证")
                                    for i, marker_id in enumerate(valid_ids):
                                        confirmed_markers.append(marker_id)
                                        confirmed_rvecs.append(rvecs[i])
                                        confirmed_tvecs.append(tvecs[i])
                                elif state is not None:
                                    # 使用世界坐标进行连续验证
                                    for i, marker_id in enumerate(valid_ids):
                                        # 计算世界坐标系位置
                                        world_position = self.calculate_aruco_position(state, tvecs[i], rvecs[i])
                                        
                                        # 验证连续检测
                                        if self.validate_consecutive_detection(world_position):
                                            confirmed_markers.append(marker_id)
                                            confirmed_rvecs.append(rvecs[i])
                                            confirmed_tvecs.append(tvecs[i])
                            
                            # 只有确认的标记才算检测成功
                            if len(confirmed_markers) > 0:
                                log(f"成功! 使用 {dict_name} + {img_name} + {param_name} 连续确认Aruco标记, ID: {[m[0] for m in confirmed_markers]}")
                                detected = True
                                
                                # 绘制坐标轴（只对确认的标记）
                                for i in range(len(confirmed_markers)):
                                    self._draw_axis(frame, self.camera_matrix, self.dist_coeffs, 
                                                   confirmed_rvecs[i], confirmed_tvecs[i], self.aruco_size)
                                    print(f"Confirmed Marker {confirmed_markers[i][0]} - 位置: {confirmed_tvecs[i].flatten()}")
                                
                                self.last_detection_result = {
                                    'rvecs': np.array(confirmed_rvecs) if confirmed_rvecs else None,
                                    'tvecs': np.array(confirmed_tvecs) if confirmed_tvecs else None,
                                    'status': 'true',
                                }
                                break
                            else:
                                # 检测到标记但未通过连续验证，继续尝试其他参数组合
                                continue
        
        # 保存结果图像（无论是否检测成功都保存以便调试）
        timestamp = time.time()
        result_path = f'/Users/consonnm/Documents/Drone/logs/aruco_{timestamp}.jpg'
        cv2.imwrite(result_path, frame)
        print(f"结果图像已保存: {result_path}")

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
    
    def calculate_aruco_position(self, state, tvec, _):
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