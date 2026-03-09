#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import math
import numpy as np

from livox_ros_driver2.msg import CustomMsg
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Float32


class WallLineDetector(object):
    def __init__(self):
        rospy.init_node("wall_line_detector_node")

        # ================= 参数读取 (适配 params.yaml 结构) =================
        # 对应 YAML 中的 wall_line_detector 层级
        param_prefix = "wall_line_detector/"
        
        self.z_center = rospy.get_param(param_prefix + "slice/z_center", 0.3)
        self.z_thickness = rospy.get_param(param_prefix + "slice/z_thickness", 0.2)

        self.min_range = rospy.get_param(param_prefix + "range/min", 0.5)
        self.max_range = rospy.get_param(param_prefix + "range/max", 6.0)

        self.dist_thresh = rospy.get_param(param_prefix + "ransac/dist_thresh", 0.05)
        self.min_inliers = rospy.get_param(param_prefix + "ransac/min_inliers", 80)
        self.max_iter = rospy.get_param(param_prefix + "ransac/max_iter", 80)

        # ================= Publisher =================
        self.pub_dir = rospy.Publisher(
            "/wall_line", Vector3Stamped, queue_size=10
        )
        self.pub_conf = rospy.Publisher(
            "/wall_line_conf", Float32, queue_size=10
        )

        # ================= Subscriber =================
        # 注意：这里订阅的话题可以在 launch 文件中用 <remap> 修改
        rospy.Subscriber(
            "/livox/lidar",
            CustomMsg,
            self.cloud_callback,
            queue_size=1
        )

        rospy.loginfo("[wall_line_detector] initialized with parameters from yaml.")

    # =================================================
    # Livox 点云回调
    # =================================================
    def cloud_callback(self, msg):
        pts = []

        # ---------- 点云切片与过滤 ----------
        # 
        for p in msg.points:
            # 过滤无效点
            if math.isnan(p.x) or math.isnan(p.y) or math.isnan(p.z):
                continue
                
            r = math.hypot(p.x, p.y)
            if r < self.min_range or r > self.max_range:
                continue

            # 高度切片过滤
            if abs(p.z - self.z_center) > self.z_thickness * 0.5:
                continue

            pts.append([p.x, p.y])

        if len(pts) < self.min_inliers:
            # 可选：发布一个空置或低置信度消息，这里选择直接返回
            return

        pts = np.asarray(pts)

        # ---------- RANSAC 算法提取墙面直线 ----------
        # 
        direction, inliers = self.ransac_line(pts)

        if direction is None or inliers < self.min_inliers:
            return
        
        # 统一向量方向：确保 x 轴始终为正（方便后续偏航角计算的一致性）
        if direction[0] < 0:
            direction = -direction

        # ---------- 发布结果 ----------
        self.publish_wall_line(direction, inliers, msg.header.stamp)

    # =================================================
    # RANSAC 直线拟合（2D）
    # =================================================
    def ransac_line(self, pts):
        best_inliers = 0
        best_dir = None

        n = pts.shape[0]
        if n < 2: return None, 0

        for _ in range(self.max_iter):
            # 随机采样两个点确定一条直线
            idx = np.random.choice(n, 2, replace=False)
            p1, p2 = pts[idx[0]], pts[idx[1]]

            v = p2 - p1
            norm = np.linalg.norm(v)
            if norm < 1e-4:
                continue
            v = v / norm

            # 向量化计算所有点到该直线的距离
            # 距离公式 d = |(P - P1) x v| (在2D中)
            diff = pts - p1
            dist = np.abs(diff[:, 0] * v[1] - diff[:, 1] * v[0])

            inliers_count = np.sum(dist < self.dist_thresh)

            if inliers_count > best_inliers:
                best_inliers = inliers_count
                best_dir = v

        return best_dir, best_inliers

    # =================================================
    # 发布墙面方向
    # =================================================
    def publish_wall_line(self, direction, inliers, stamp):
        msg_dir = Vector3Stamped()
        msg_dir.header.stamp = stamp
        msg_dir.header.frame_id = "livox_frame" # 坐标系名称，需与 TF 树匹配
        msg_dir.vector.x = float(direction[0])
        msg_dir.vector.y = float(direction[1])
        msg_dir.vector.z = 0.0

        msg_conf = Float32()
        msg_conf.data = float(inliers)

        self.pub_dir.publish(msg_dir)
        self.pub_conf.publish(msg_conf)


if __name__ == "__main__":
    try:
        WallLineDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass