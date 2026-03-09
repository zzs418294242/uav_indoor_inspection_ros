#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import tf
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Float32

class YawAlignmentNode:
    def __init__(self):
        rospy.init_node("yaw_alignment_node")

        # ================= 状态变量 =================
        self.current_yaw = 0.0
        self.target_yaw = 0.0
        
        # 滤波缓冲区，防止 LiDAR 原始数据跳变导致飞控抖动
        self.error_buffer = []
        self.buffer_size = 10 

        # ================= Subscriber =================
        # 1. 订阅无人机里程计 (获取当前全局航向)
        rospy.Subscriber("/mavros/local_position/odom", Odometry, self.local_pos_cb)
        
        # 2. 订阅墙面向量 (此时默认该向量就在机体平行坐标系下)
        rospy.Subscriber("/wall_line", Vector3Stamped, self.wall_line_cb)

        # ================= Publisher =================
        # 发布给第三模块（控制模块）
        self.pub_target_yaw = rospy.Publisher("/target_yaw", Float32, queue_size=1)

        rospy.loginfo("[yaw_alignment] Node started. Assuming LiDAR is aligned with Base Link.")

    def local_pos_cb(self, msg):
        """
        同步获取无人机当前的全局航向
        """
        ori = msg.pose.pose.orientation
        quat = [ori.x, ori.y, ori.z, ori.w]
        # 转换四元数为 Euler Yaw
        _, _, self.current_yaw = tf.transformations.euler_from_quaternion(quat)

    def wall_line_cb(self, msg):
        """
        计算逻辑：
        1. 向量 (x, y) 代表墙在机体坐标系下的朝向
        2. arctan2(y, x) 得到机头相对于墙的偏差角
        3. 目标 Yaw = 当前 Yaw + 偏差角
        """
        vx = msg.vector.x
        vy = msg.vector.y

        # 计算机头偏角 (Relative Alpha)
        alpha = np.arctan2(vy, vx)

        # ---------------------------------------------------------
        # 核心：180度多解处理
        # 墙是直线，RANSAC 给出的向量可能指向前方也可能指向后方。
        # 我们只希望无人机转动幅度最小（不超过 90 度）。
        # ---------------------------------------------------------
        if alpha > np.pi / 2:
            alpha -= np.pi
        elif alpha < -np.pi / 2:
            alpha += np.pi

        # 滑动平均滤波，让输出的 target_yaw 更平滑
        self.error_buffer.append(alpha)
        if len(self.error_buffer) > self.buffer_size:
            self.error_buffer.pop(0)
        
        smoothed_alpha = sum(self.error_buffer) / len(self.error_buffer)

        # 计算全局目标航向并归一化到 [-pi, pi]
        target = self.current_yaw + smoothed_alpha
        self.target_yaw = (target + np.pi) % (2 * np.pi) - np.pi

        # 发布目标
        self.pub_target_yaw.publish(self.target_yaw)

    def run(self):
        rospy.spin()

if __name__ == "__main__":
    node = YawAlignmentNode()
    node.run()