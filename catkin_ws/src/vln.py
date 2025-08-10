#!/usr/bin/env python
import base64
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
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, PointCloud2
from state import State
from std_msgs.msg import Int32, String


class VLNDemoMock:
    def __init__(self):
        self.state = State()
        self.llm = LLM(base_url=os.getenv("LLM_BASE_URL"), model_name=os.getenv("LLM_MODEL_NAME"))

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

        # log some infos
        rospy.loginfo("system_prompt: %s", str(self.llm.system_prompt))

    def execute_action(self, command_json) -> bool:
        func_name = command_json["function"]
        if func_name in self.control.available_methods:
            return self.control.execute_command(self.state, command_json)
        elif func_name == "stop":
            return ActionResult.STOP
        else:
            rospy.logerr("Invalid function name: %s", func_name)
            return ActionResult.FAIL

    def llm_gen(self):
        cmd = self.llm.gen(self.state.instruction, self.state.image)
        cmd = json.loads(cmd)
        self.state.update(updated_image=False)
        rospy.loginfo("-->> gen cmd: %s", cmd)
        return cmd

    def action(self):
        while True:
            try:
                if not self.state.updated_image:
                    # rospy.loginfo("waiting for image update...")
                    continue
                if self.should_stop():
                    break
                cmd = self.llm_gen()
                result = self.execute_action(cmd)
                if result == ActionResult.STOP:
                    break
            except Exception as e:
                rospy.logerr("Error in action: %s", e)

    def should_stop(self):
        # TODO:
        # Threshold for detection (adjust as needed)
        threshold = 0.45
        # check if the image contains the marker
        if self.state.image is None or self.marker_template is None:
            return False

        try:
            # Decode base64 image to numpy array
            image_data = base64.b64decode(self.state.image)
            nparr = np.frombuffer(image_data, np.uint8)
            current_image = cv2.imdecode(nparr, cv2.IMREAD_GRAYSCALE)

            if current_image is None:
                return False

            # Multi-scale template matching to handle size variations from different heights
            max_confidence = 0
            scales = [0.5, 0.75, 1.0, 1.25, 1.5]  # Different scales to try

            for scale in scales:
                # Resize template for current scale
                template_height, template_width = self.marker_template.shape
                new_width = int(template_width * scale)
                new_height = int(template_height * scale)

                if new_width > current_image.shape[1] or new_height > current_image.shape[0]:
                    continue

                scaled_template = cv2.resize(self.marker_template, (new_width, new_height))

                # Template matching with scaled template
                result = cv2.matchTemplate(current_image, scaled_template, cv2.TM_CCOEFF_NORMED)
                _, scale_max_val, _, _ = cv2.minMaxLoc(result)

                if scale_max_val > max_confidence:
                    max_confidence = scale_max_val

            marker_detected = max_confidence >= threshold

            if marker_detected:
                rospy.loginfo("Marker detected! Confidence: %.3f", max_confidence)

            return marker_detected

        except Exception as e:
            rospy.logerr("Error in marker detection: %s", e)
            return False

    def finish(self):
        # 发送状态为0的消息，表示任务结束
        status_msg = Int32()
        status_msg.data = 0
        self.status_pub.publish(status_msg)

    def instruction_callback(self, msg):
        """
        Callback function for receiving instruction messages
        """
        self.state.instruction = msg.data
        self.action()
        self.finish()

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
        # 1. 用Pillow解码为PIL.Image对象
        # image = Image.open(io.BytesIO(msg.data))
        # # 2. 转为numpy数组（格式为HWC，RGB）
        # np_image = np.array(image)
        # self.state.image = np_image


if __name__ == "__main__":
    print("VLN Node Starting...")
    try:
        vln_mock = VLNDemoMock()
        rospy.spin()  # 保持节点运行
    except Exception:
        import traceback

        traceback.print_exc()
        pass
