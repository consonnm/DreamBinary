#!/usr/bin/env python
import base64
from datetime import datetime
import json

import os

import cv2
import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf
from constant import MARKER_IMG_PATH
from control import ActionResult, PositionController
from geometry_msgs.msg import Twist
from llm import LLM
from magv_vln_msgs.msg import PositionCommand
from arucoDetector import ArucoDetector
# from catkin_ws.src.arucoDetector import find_marker
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, PointCloud2
from state import State
from std_msgs.msg import Int32, String
from logger_config import log



class VLNDemoMock:
    def __init__(self):
        
        self.state = State()
        self.llm = LLM(base_url=os.getenv("LLM_BASE_URL"), model_name=os.getenv("LLM_MODEL_NAME"))
        self.aruco_detector = ArucoDetector()
        



        # Load marker template for detection
        if os.path.exists(MARKER_IMG_PATH):
            self.marker_template = cv2.imread(MARKER_IMG_PATH, cv2.IMREAD_GRAYSCALE)
        else:
            rospy.logwarn("Marker template not found at: %s", MARKER_IMG_PATH)
            self.marker_template = None

        # 初始化节点
        rospy.init_node("vln_demo_mock", anonymous=True)

        # 创建发布者，发布到/status话题
        self.status_pub = rospy.Publisher("/status", Int32, queue_size=10)
        self.target_pub_discrete = rospy.Publisher("/magv/planning/pos_cmd", PositionCommand, queue_size=10)
        self.target_pub_continuous = rospy.Publisher("/magv/omni_drive_controller/cmd_vel", Twist, queue_size=10)
        self.control = PositionController(self.target_pub_discrete)

        # 创建订阅者，订阅各类话题
        rospy.Subscriber("/instruction", String, self.instruction_callback)
        rospy.Subscriber("/magv/odometry/gt", Odometry, self.odometry_callback)
        rospy.Subscriber("/magv/scan/3d", PointCloud2, self.pointcloud_callback)
        rospy.Subscriber("/magv/camera/image_compressed/compressed", CompressedImage, self.image_callback)

        self.control_timer = rospy.Timer(rospy.Duration(0.2), self.control_loop)
        
        
        
    def control_loop(self, event):
        log("Control loop triggered")
        if not self.state.tasks:
            log("No tasks to execute, waiting for instruction...")
            return
        if self.state.detected_aruco:
            log("Aruco marker detected, proceeding to action_aruco")
            if self.state.x - self.state.aruco_position[0] < 0.1 and \
                self.state.y - self.state.aruco_position[1] < 0.1:
                    log("Reached Aruco marker position, stopping control.")
                    self.finish()
                    return
        else:
            # 执行当前任务
            task = self.state.tasks[self.state.current_task_index]
            action = task.get("action")
            target = task.get("target")
            if(action == 'GOTO'):
                cmd = {
                    "function": "forward",
                    "args": {   
                        "distance": 2.0  
                    }    
                }
                self.execute_action(cmd)
                log("CMD: %s", cmd)
            elif(action == 'turn'):
                
                if target == "left":
                    cmd = {
                        "function": "turn",
                        "args": {
                            "dyaw": -90  # 向左转90度
                        }
                    }
                    self.execute_action(cmd)
                    log("CMD: %s", cmd)
                elif target == "right":
                    cmd = {
                        "function": "turn",
                        "args": {
                            "dyaw": 90  # 向右转90度
                        }
                    }
                    self.execute_action(cmd)
                    log("CMD: %s", cmd)
                elif target == "back":
                    cmd = {
                        "function": "turn",
                        "args": {
                            "dyaw": 180  # 向后转180度
                        }
                    }
                    self.execute_action(cmd)
                    log("CMD: %s", cmd)
            elif(action == 'STOP'):
                if self.state.detected_aruco == False:
                    log("Aruco marker not detected, continuing to move forward")
                    cmd = {
                        "function": "forward",
                        "args": {
                            "distance": 2.0  
                        }
                    }
                    self.execute_action(cmd)
                    log("CMD: %s", cmd)
        
        
        # 如果当前是前进任务
        if self.state.tasks and self.state.tasks[self.state.current_task_index]["action"] == "GOTO":
            # 检查是否到达目标位置
            arrived = self.llm.check_arrival(self.state.image, self.state.tasks[self.state.current_task_index].get("target"))
            if arrived["arrived"]:
                log("Arrived at target: %s", self.state.tasks[self.state.current_task_index].get("target"))
                self.state.current_task_index += 1
                # 执行到最后一个任务更新last_action
                if self.state.tasks[self.state.current_task_index]["action"] == "STOP":
                    self.state.last_action = True
                    log("Last action completed, setting last_action to True")
                    
                    
        if self.state.last_action:
           status = self.aruco_detector.detect_aruco_from_image(self.state.image)
           if status['status'] == 'true':
                log("Aruco marker detected, proceeding to action_aruco")
                self.state.detected_aruco = True
                self.state.aruco_position = self.aruco_detector.calculate_aruco_position(self.state, status['tvecs'][0], status['rvecs'][0])
                log("Aruco marker position: %s", self.state.aruco_position)
                cmd = {
                    "function": "move_point",
                    "args": {
                        "x": self.state.aruco_position[0],
                        "y": self.state.aruco_position[1],
                        "z": self.state.z,           
                        "yaw": 0
                    }
                }
                self.execute_action(cmd)
                log("CMD: %s", cmd)
                    
                    
    def execute_action(self, command_json) -> bool:
        func_name = command_json["function"]
        if func_name in self.control.available_methods:
            return self.control.execute_command(self.state, command_json)
        else:
            rospy.logerr("Invalid function name: %s", func_name)
            return ActionResult.FAIL
                    

    def finish(self):
        # 发送状态为0的消息，表示任务结束
        status_msg = Int32()
        status_msg.data = 0
        self.status_pub.publish(status_msg)

    def instruction_callback(self, msg):
        """
        Callback function for receiving instruction messages
        """
        
        #测试多条指令
        # walk forward to the tree, then turn right, bypass pedestrians and continue to the bench
        # move forward to the tree, turn right, go straight and stop at the traffic cone
        
        self.state.instruction = msg.data
        tasks = self.llm.parse_instruction(self.state.instruction)
        for task in tasks:
            action = task.get("action")
            target = task.get("target")
            self.state.add_task(action, target)


    def odometry_callback(self, msg):
        """
        Callback function for receiving odometry messages
        """
        # print("-->> odometry_callback")
        # print(str(msg))

        # 提取四元数
        orientation_q = msg.pose.pose.orientation
        quaternion = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        # 转换为欧拉角
        (roll, pitch, yaw) = tf.transformations.euler_from_quaternion(quaternion)
        # magv当前的位置信息保存在msg.pose.pose下（注意有两层pose）
        # magv当前的速度信息保存在msg.twist.twist下（注意有两层twist）
        self.state.update(
            x=msg.pose.pose.position.x,
            y=msg.pose.pose.position.y,
            yaw=yaw,
            vel_x=msg.twist.twist.linear.x,
            vel_y=msg.twist.twist.linear.y,
            vel_yaw=msg.twist.twist.angular.z,
        )

    # 这里是一个输出全部点云数据的示例，仅作参考
    # 这里使用senser_msgs解析和操作 PointCloud2 数据的工具库，选手也可以自行选用其他库，如ros_numpy
    def pointcloud_callback(self, msg):
        """
        Callback function for receiving pointcloud messages
        """
        # 读取点云中的点，并滤除异常值
        points = pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        self.state.pointcloud = list(points)

    # 这里是一个输出接收图像的示例，仅作参考
    # 这里使用numpy和Pillow库处理压缩图像
    def image_callback(self, msg):
        """
        Callback function for receiving compressed image messages using Pillow
        """
        base64_image = base64.b64encode(msg.data).decode("utf-8")
        self.state.update(
            image=base64_image,
            updated_image=True,
        )
        
           


if __name__ == "__main__":

    try:
        vln_mock = VLNDemoMock()
        rospy.spin()  # 保持节点运行
    except Exception:
        import traceback

        traceback.print_exc()
        pass
