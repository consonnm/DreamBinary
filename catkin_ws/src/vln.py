#!/usr/bin/env python
import base64
from datetime import datetime
import json
import math
import threading

import os

import cv2
import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf
import message_filters
from constant import MARKER_IMG_PATH
from control import ActionResult, VelocityController
from geometry_msgs.msg import Twist
from llm import LLM
from magv_vln_msgs.msg import PositionCommand
from aruco_detector import ArucoDetector
# from catkin_ws.src.arucoDetector import find_marker
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, PointCloud2
from state import State
from std_msgs.msg import Int32, String
from logger_config import log
from utils import find_common_points
from point import Map, PointProcessor, PointTransformer
from debug import vis_pointcloud



class VLNDemoMock:
    def __init__(self):
        
        
        # 初始化节点后再创建Map，确保ROS参数可用
        rospy.init_node("vln_demo_mock", anonymous=True)
        
        # 初始化各个组件
        self.map = Map()
        self.state = State()
        self.aruco_detector = ArucoDetector()
        self.point_processor = PointProcessor()
        self.point_transformer = PointTransformer()
        
        # 添加初始化标志
        self.initial_alignment_done = False
                
        self.llm = LLM(base_url=os.getenv("LLM_BASE_URL"), model_name=os.getenv("LLM_MODEL_NAME"))
        
        

        # Load marker template for detection
        if os.path.exists(MARKER_IMG_PATH):
            self.marker_template = cv2.imread(MARKER_IMG_PATH, cv2.IMREAD_GRAYSCALE)
        else:
            rospy.logwarn("Marker template not found at: %s", MARKER_IMG_PATH)
            self.marker_template = None


        # 创建发布者，发布到/status话题
        self.status_pub = rospy.Publisher("/status", Int32, queue_size=10)
        self.target_pub_discrete = rospy.Publisher("/magv/planning/pos_cmd", PositionCommand, queue_size=10)
        self.target_pub_continuous = rospy.Publisher("/magv/omni_drive_controller/cmd_vel", Twist, queue_size=10)
        self.velocity_control = VelocityController(self.target_pub_continuous)

        # 确保所有组件初始化完成后再创建订阅者
        rospy.loginfo("All components initialized, starting subscribers...")
        rospy.Subscriber("/instruction", String, self.instruction_callback)
        rospy.Subscriber("/magv/camera/image_compressed/compressed", CompressedImage, self.image_callback)
        
        # 单独的里程计订阅者（用于状态更新）
        rospy.Subscriber("/magv/odometry/gt", Odometry, self.odometry_callback)
        
        # 创建时间同步的订阅者（仅用于点云和地图更新）
        self.odom_sub = message_filters.Subscriber("/magv/odometry/gt", Odometry)
        self.pc_sub = message_filters.Subscriber("/magv/scan/3d", PointCloud2)
        
        # 使用ApproximateTimeSynchronizer进行时间同步
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.odom_sub, self.pc_sub], 
            queue_size=15, 
            slop=0.01  # 10ms容差
        )
        self.sync.registerCallback(self.synchronized_callback)


        self.control_timer = rospy.Timer(rospy.Duration(0.1), self.velocity_control_loop, oneshot=True)
        self.aruco_detection_timer = rospy.Timer(rospy.Duration(0.1), self.aruco_detection_loop, oneshot=True)
        self.llm_detection_timer = rospy.Timer(rospy.Duration(0.1), self.llm_target_detection_loop, oneshot=True)
        
        rospy.loginfo("VLN system initialization complete")
    
    def velocity_control_loop(self, _):
        """
        使用速度控制实现相同功能的主循环
        """
        while not rospy.is_shutdown():
            # log("Velocity control loop iteration...")
            # 检查点云数据是否就绪
            if self.state.world_points is None:
                log("Waiting for point cloud data...")
                rospy.sleep(0.1)
                continue
            
            with self.state.position_update_lock:
                position_ready = self.state.position_update_done
            if not position_ready:
                log("Waiting for position update...")
                rospy.sleep(0.1)
                continue
            
            # 在第一次里程计更新后执行初始停止
            if not self.initial_alignment_done:
                log("Initial velocity control setup...")
                self.velocity_control.stop(self.state)
                self.initial_alignment_done = True
                rospy.sleep(0.1)
                continue
                
            if not self.state.tasks:
                # log("No tasks to execute, waiting for instruction...")
                self.velocity_control.stop(self.state)
                rospy.sleep(0.1)
                continue
                
            if self.state.detected_aruco:
                # log("Aruco marker detected, stopping vehicle")
                # self.velocity_control.stop(self.state)
                if self.state.aruco_position is not None and \
                   abs(self.state.x - self.state.aruco_position[0]) < 0.1 and \
                   abs(self.state.y - self.state.aruco_position[1]) < 0.1:
                    log("Reached Aruco marker position, stopping control.")
                    self.finish()
                    return
                else:
                    continue  # 等待Aruco定位完成后再继续
            else:
                
                task = self.state.tasks[self.state.current_task_index]
                
                action = task.get("action")
                target = task.get("target")
                
                if action == 'GOTO':
                    # 倒数第二个任务开始半速行驶
                    if self.state.current_task_index >= len(self.state.tasks) - 2:
                        speed = 0.5
                    else:
                        speed = 0.8
                    # 持续向前移动直到检测到目标
                    self.velocity_control.forward(self.state, speed=speed)
                    # log("CMD: forward with velocity control at speed %.1f", speed)
                    
                elif action == 'TURN':
                    # 基于时间的转向控制
                    angular_speed = 1.0  # 角速度 rad/s
                    
                    if target == "left":
                        # 左转：当前角度加π/2后对齐到标准方向
                        desired_yaw = self.velocity_control._normalize_angle(self.state.yaw + math.pi / 2)
                        target_yaw = self.velocity_control._get_nearest_cardinal_direction(desired_yaw)
                        # log("CMD: executing left turn to %.3f rad", target_yaw)
                        
                    elif target == "right":
                        # 右转：当前角度减π/2后对齐到标准方向
                        desired_yaw = self.velocity_control._normalize_angle(self.state.yaw - math.pi / 2)
                        target_yaw = self.velocity_control._get_nearest_cardinal_direction(desired_yaw)
                        # log("CMD: executing right turn to %.3f rad", target_yaw)
                        
                    elif target == "back":
                        # 后转：当前角度加π后对齐到标准方向
                        desired_yaw = self.velocity_control._normalize_angle(self.state.yaw + math.pi)
                        target_yaw = self.velocity_control._get_nearest_cardinal_direction(desired_yaw)
                        # log("CMD: executing back turn to %.3f rad", target_yaw)
                    
                    # 执行精确转向
                    self.velocity_control.turn(self.state, angular_speed=angular_speed, target_yaw=target_yaw)
                    
                    self.state.current_task_index += 1
                    
                elif action == 'STOP':
                    if not self.state.detected_aruco:
                        speed = 0.5
                        self.velocity_control.forward(self.state, speed=speed)
                        # log("CMD: forward with velocity control at speed %.1f", speed)
   
                
            # 检查目标检测和避障逻辑
            if self.state.tasks and self.state.tasks[self.state.current_task_index]["action"] == "GOTO":
                if self.map.has_target_nearby(self.state):
                    self.velocity_control.stop(self.state)
                    log("Target nearby detected, stopping vehicle")
                    with open(f"/user_log/target_point_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg", "wb") as f:
                        f.write(base64.b64decode(self.state.image))
                    if not self.state.llm_target_detected:
                        log("Detected obstacle cluster, starting 90-degree avoidance maneuver")
                        self.velocity_control.execute_obstacle_avoidance(self.state)
                    else:
                        log("Target nearby detected, proceeding to next task")
                        self.state.current_task_index += 1
                        if self.state.current_task_index < len(self.state.tasks) and self.state.tasks[self.state.current_task_index]["action"] == "STOP":
                            self.state.last_action = True
                            log("Last action completed, setting last_action to True")
                        self.state.llm_target_detected = False
    
    def aruco_detection_loop(self, _):
        """
        ArUco检测循环，只触发一次持续运行
        """
        while not rospy.is_shutdown():
            # 如果图像未更新则继续等待
            if not self.state.updated_image_aruco:
                rospy.sleep(0.1)
                continue
            if len(self.state.tasks) < 1:
                rospy.sleep(0.1)
                continue
            # 只在倒数第二个任务开始且未检测到ArUco时进行检测
            if (self.state.current_task_index >= len(self.state.tasks) - 2 and 
                not self.state.detected_aruco and 
                self.state.image is not None):
                
                status = self.aruco_detector.detect_aruco_from_image(self.state.image)
                # log("Aruco detection status: %s", status)
                
                if status['status'] == 'true':
                    log("Aruco marker detected, stopping and positioning")
                    self.velocity_control.stop(self.state)
                    self.state.detected_aruco = True
                    self.state.aruco_position = self.aruco_detector.calculate_aruco_position(
                        self.state, status['tvecs'][0], status['rvecs'][0])
                    log("Aruco marker position: %s", self.state.aruco_position)
                    
                    # 使用速度控制移动到Aruco位置
                    self.velocity_control.move(
                        self.state, 
                        x=self.state.aruco_position[0],
                        y=self.state.aruco_position[1]
                    )
                    log("CMD: move to Aruco position using velocity control")
            
            # 重置图像更新标志
            self.state.updated_image_aruco = False
            rospy.sleep(0.1)
    
    def llm_target_detection_loop(self, _):
        """
        LLM目标检测循环，只触发一次持续运行
        """
        while not rospy.is_shutdown():
            # 如果图像未更新则继续等待
            if not self.state.updated_image_llm:
                rospy.sleep(0.1)
                continue
                
            # 只在有任务且未检测到目标时进行检测
            if (self.state.tasks and 
                self.state.current_task_index < len(self.state.tasks) and
                not self.state.llm_target_detected and 
                self.state.image is not None):
                
                current_task = self.state.tasks[self.state.current_task_index]
                target = current_task.get("target")
                
                if target:  # 只有当存在目标时才进行检测
                    arrived = self.llm.check_arrival(self.state.image, target)
                    if arrived["arrived"]:
                        self.state.llm_target_detected = True
                        log("LLM detected target: %s", target)
            
            # 重置图像更新标志
            self.state.updated_image_llm = False
            rospy.sleep(0.1)
                
    
    
       
    def synchronized_callback(self, odom_msg, pc_msg):
        """
        同步处理点云数据和地图更新的回调函数
        使用多帧共同点检测来过滤动态障碍物
        """
            
        # 使用同步的里程计数据处理点云
        orientation_q = odom_msg.pose.pose.orientation
        quaternion = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (_, _, yaw) = tf.transformations.euler_from_quaternion(quaternion)
        
        current_position = (odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y, odom_msg.pose.pose.position.z)
        current_yaw = yaw

        points = pc2.read_points(pc_msg, field_names=("x", "y", "z"), skip_nans=True)
        points = np.array(list(points))
        
        base_points = self.point_transformer.lidar2base(points)
        world_points = self.point_transformer.base2map(base_points, current_position, current_yaw)
        
        # 过滤点云并获取过滤后的结果
        filtered_lidar, filtered_base, filtered_world = self.point_processor.filter_points(
            points, base_points, world_points)
        
        # 添加当前帧的世界坐标点云到历史缓存
        self.state.add_world_points_frame(filtered_world)
        
        # 使用多帧共同点检测过滤动态障碍物
        if self.state.has_enough_frames():
            # 获取多帧中的共同点（静态障碍物）
            static_world_points = find_common_points(
                self.state.get_recent_world_frames(), 
                tolerance=0.1  # 世界坐标系中的距离容差10cm
            )
            # log("Multi-frame fusion: {} static points from {} frames".format(
            #     len(static_world_points) if static_world_points is not None else 0,
            #     len(self.state.get_recent_world_frames())
            # ))
            
            # 使用静态点更新状态
            self.state.update(
                lidar_points=filtered_lidar, 
                base_points=filtered_base, 
                world_points=static_world_points
            )
        else:
            # # 帧数不够时使用当前帧数据
            # log("Insufficient frames for fusion: {}/{}".format(
            #     len(self.state.world_points_history), 
            #     self.state.min_frames_for_fusion
            # ))
            self.state.update(
                lidar_points=filtered_lidar, 
                base_points=filtered_base, 
                world_points=filtered_world
            )
        
        # 更新地图
        self.map.update(self.state)

    
        

    

    

    def instruction_callback(self, msg):
        """
        Callback function for receiving instruction messages
        """
        
        self.state.instruction = msg.data
        tasks = self.llm.parse_instruction(self.state.instruction)
        for task in tasks:
            action = task.get("action")
            target = task.get("target")
            self.state.add_task(action, target)
        #如果最后一个任务不是STOP，则添加一个STOP任务
        if self.state.tasks and self.state.tasks[-1]["action"] != "STOP":
            self.state.add_task("STOP", "")


    


    def odometry_callback(self, msg):
        """
        里程计回调函数，仅用于状态更新
        """
        # 提取四元数
        orientation_q = msg.pose.pose.orientation
        quaternion = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        # 转换为欧拉角
        (_, _, yaw) = tf.transformations.euler_from_quaternion(quaternion)
        
        # 新位置数据
        new_x = msg.pose.pose.position.x
        new_y = msg.pose.pose.position.y
        new_yaw = yaw
        
        # 更新状态（用于控制逻辑）
        self.state.update(
            x=new_x,
            y=new_y,
            yaw=new_yaw,
            vel_x=msg.twist.twist.linear.x,
            vel_y=msg.twist.twist.linear.y,
            vel_yaw=msg.twist.twist.angular.z,
        )
        # 标记位置已更新
        with self.state.position_update_lock:
            self.state.position_update_done = True

    
    def image_callback(self, msg):
        """
        Callback function for receiving compressed image messages using Pillow
        """
        
        base64_image = base64.b64encode(msg.data).decode("utf-8")
        self.state.update(
            image=base64_image,
            updated_image_aruco=True,
            updated_image_llm=True,
        )
        
        
        
    
        
    def execute_action(self, command_json) -> bool:
        func_name = command_json["function"]
        if func_name in self.control.available_methods:
            return self.control.execute_command(self.state, command_json)
        else:
            log("Invalid function name: %s", func_name)
            return ActionResult.FAIL
                    

    def finish(self):
        # 发送状态为0的消息，表示任务结束
        status_msg = Int32()
        status_msg.data = 0
        self.status_pub.publish(status_msg)

        # # 停止定时器
        # if hasattr(self, 'control_timer'):
        #     self.control_timer.shutdown()
        #     log("Control timer stopped")
    
            
        # # 延迟后关闭节点
        # rospy.Timer(rospy.Duration(10.0), self._delayed_shutdown, oneshot=True)
        # log("System will shutdown in 2 seconds...")      


if __name__ == "__main__":

    try:
        vln_mock = VLNDemoMock()
        rospy.spin()  # 保持节点运行
    except Exception:
        import traceback

        traceback.print_exc()
        pass
