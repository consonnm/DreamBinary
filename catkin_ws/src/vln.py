#!/usr/bin/env python
import io
import os

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf
from control import PositionController
from geometry_msgs.msg import Twist
from llm import LLM
from magv_vln_msgs.msg import PositionCommand
from nav_msgs.msg import Odometry
from PIL import Image
from sensor_msgs.msg import CompressedImage, PointCloud2
from state import State
from std_msgs.msg import Int32, String


class VLNDemoMock:
    def __init__(self):
        self.state = State()
        self.llm = LLM(base_url=os.getenv("LLM_BASE_URL"), model_name=os.getenv("LLM_MODEL_NAME")) 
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

    def execute_action(self, command_json) -> bool:
        return self.control.execute_command(self.state, command_json)

    def llm_gen(self):
        command_list = [
            {"function": "forward", "args": {"distance": -1.0}},
            {"function": "turn", "args": {"dyaw": 90.0}},
            {"function": "turn", "args": {"dyaw": -90.0}},
            {"function": "forward", "args": {"distance": 1.0}},
            {"function": "move", "args": {"dx": 1.0, "dy": -1.0, "dyaw": 30.0}},
        ]
        import random

        return random.choice(command_list)

    def action(self):
        for _ in range(5):
            action_json = self.llm_gen()
            self.execute_action(action_json)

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
        rospy.loginfo("-->> test llm gen")
        rospy.loginfo("instruction: %s", self.state.instruction)
        rospy.loginfo("response: %s", str(self.llm.gen(self.state.instruction)))
        rospy.loginfo("--<< test llm gen")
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
        # 1. 用Pillow解码为PIL.Image对象
        image = Image.open(io.BytesIO(msg.data))
        # 2. 转为numpy数组（格式为HWC，RGB）
        np_image = np.array(image)
        self.state.image = np_image


if __name__ == "__main__":
    print("VLN Node Starting...")
    try:
        vln_mock = VLNDemoMock()
        rospy.spin()  # 保持节点运行
    except Exception:
        import traceback

        traceback.print_exc()
        pass


