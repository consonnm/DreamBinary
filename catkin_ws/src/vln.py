#!/usr/bin/env python
import io

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf
from control import PositionController
from geometry_msgs.msg import Twist
from magv_vln_msgs.msg import PositionCommand
from nav_msgs.msg import Odometry
from PIL import Image
from sensor_msgs.msg import CompressedImage, PointCloud2
from state import State
from std_msgs.msg import Int32, String


class VLNDemoMock:
    def __init__(self):
        # 初始化节点
        rospy.init_node("vln_demo_mock", anonymous=True)

        # 创建发布者，发布到/status话题
        self.status_pub = rospy.Publisher("/status", Int32, queue_size=10)
        self.target_pub_discrete = rospy.Publisher("/magv/planning/pos_cmd", PositionCommand, queue_size=10)
        self.target_pub_continuous = rospy.Publisher("/magv/omni_drive_controller/cmd_vel", Twist, queue_size=10)

        # 创建订阅者，订阅各类话题
        rospy.Subscriber("/instruction", String, self.instruction_callback)
        rospy.Subscriber("/magv/odometry/gt", Odometry, self.odometry_callback)
        rospy.Subscriber("/magv/scan/3d", PointCloud2, self.pointcloud_callback)
        rospy.Subscriber("/magv/camera/image_compressed/compressed", CompressedImage, self.image_callback)

        rospy.loginfo("VLN Demo Mock node started, waiting for instruction...")
        self.state = State()
        self.control = PositionController(self.target_pub_discrete)

    def instruction_callback(self, msg):
        """
        Callback function for receiving instruction messages
        """
        rospy.loginfo("Received instruction: %s", msg.data)
        rospy.loginfo("Processing, waiting 2 seconds...")
        rospy.loginfo("Processing, waiting 2 seconds...")

        # 等待2秒
        rospy.sleep(2.0)

        self.control.move(self.state, dx=-1.0)

        rospy.sleep(3.0)

        self.control.turn(self.state, dyaw=90.0)

        rospy.sleep(3.0)

        self.control.turn(self.state, dyaw=-90.0)

        rospy.sleep(2.0)

        self.control.move(self.state, dx=3.0)

        rospy.sleep(2.0)

        # 发送状态为0的消息，表示任务结束
        status_msg = Int32()
        status_msg.data = 0
        self.status_pub.publish(status_msg)
        rospy.loginfo("Status sent: 0")

    def odometry_callback(self, msg):
        """
        Callback function for receiving odometry messages
        """
        # rospy.loginfo("Received odometry: %s", msg)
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
        # 计算点云数量
        len(list(points))
        # rospy.loginfo("Received pointcloud of number: %d", pc_number)
        # 打印每个点
        for point in points:
            x, y, z = point
            # rospy.loginfo("Point: x=%f, y=%f, z=%f", x, y, z)

    # 这里是一个输出接收图像的示例，仅作参考
    # 这里使用numpy和Pillow库处理压缩图像
    def image_callback(self, msg):
        """
        Callback function for receiving compressed image messages using Pillow
        """
        # 1. 用Pillow解码为PIL.Image对象
        image = Image.open(io.BytesIO(msg.data))
        # 2. 转为numpy数组（格式为HWC，RGB）
        np.array(image)
        # rospy.loginfo("Received image of shape: %s", np_image.shape)
        # 例如：显示图片（调试时用，Pillow自带show方法）
        # image.show()


if __name__ == "__main__":
    try:
        vln_mock = VLNDemoMock()
        rospy.spin()  # 保持节点运行
    except Exception:
        import traceback

        traceback.print_exc()
        pass
