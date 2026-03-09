#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import tf
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32, Bool

class YawController:
    def __init__(self):
        rospy.init_node("yaw_controller_node")

        # ================= 内部状态 =================
        self.current_odom = None      # 实时里程计数据
        self.current_odom_header = None  # 里程计的 header 信息
        self.locked_pose = None       # 触发瞬间锁定的位置坐标
        self.latest_target_yaw = None # 模块二传来的目标航向
        self.is_running = False       # 执行开关

        # ================= Publisher =================
        # 对接 MAVROS 的本地位置控制接口
        self.local_pos_pub = rospy.Publisher(
            "mavros/setpoint_position/local", PoseStamped, queue_size=10
        )

        # ================= Subscriber =================
        # 1. 订阅里程计：获取无人机当前的 X, Y, Z
        rospy.Subscriber("/mavros/local_position/odom", Odometry, self.odom_cb)
        
        # 2. 订阅逻辑模块：获取计算好的全局目标航向
        rospy.Subscriber("/target_yaw", Float32, self.yaw_target_cb)
        
        # 3. 订阅触发指令：接收 True 开始执行，接收 False 停止
        rospy.Subscriber("/yaw_align/execute", Bool, self.trigger_cb)

        rospy.loginfo("[yaw_controller] 执行节点已就绪，等待触发信号...")

    def odom_cb(self, msg):
        """实时更新当前位置，供触发瞬间锁定使用"""
        self.current_odom = msg.pose.pose
        self.current_odom_header = msg.header  # 保存 header 信息用于坐标系匹配

    def yaw_target_cb(self, msg):
        """更新最新的目标偏航角"""
        self.latest_target_yaw = msg.data

    def trigger_cb(self, msg):
        """一键对齐触发逻辑"""
        if msg.data is True:
            if self.current_odom is not None:
                # 【核心逻辑】在触发的一瞬间，锁死当前的 XYZ 坐标
                self.locked_pose = self.current_odom.position
                self.is_running = True
                rospy.loginfo(">>> 收到指令：锁定当前位置 (X:%.2f, Y:%.2f, Z:%.2f)，开始对齐...", 
                              self.locked_pose.x, self.locked_pose.y, self.locked_pose.z)
            else:
                rospy.logerr(">>> 触发失败：尚未收到里程计数据，无法锁定位置！")
        else:
            if self.is_running:
                self.is_running = False
                rospy.loginfo(">>> 指令结束：停止偏航修正，释放控制权。")

    def publish_setpoint(self):
        """发布控制指令，包含坐标系同步逻辑"""
        if not self.is_running or self.locked_pose is None or self.latest_target_yaw is None:
            return

        msg = PoseStamped()
        
        # 【核心处理】动态匹配坐标系
        # 优先使用里程计传来的 frame_id (通常是 'map' 或 'odom')
        # 这保证了 setpoint_position/local 的坐标系与偏向角计算后的绝对坐标系完全一致
        if self.current_odom_header is not None:
            msg.header.frame_id = self.current_odom_header.frame_id
        else:
            msg.header.frame_id = "map" # 默认备选
            
        msg.header.stamp = rospy.Time.now()

        # 1. 位置锁定（在世界参考系下的坐标）
        msg.pose.position.x = self.locked_pose.x
        msg.pose.position.y = self.locked_pose.y
        msg.pose.position.z = self.locked_pose.z

        # 2. 航向设定（已经是叠加后的绝对 Yaw）
        q = tf.transformations.quaternion_from_euler(0, 0, self.latest_target_yaw)
        msg.pose.orientation.x = q[0]
        msg.pose.orientation.y = q[1]
        msg.pose.orientation.z = q[2]
        msg.pose.orientation.w = q[3]

        self.local_pos_pub.publish(msg)

    def run(self):
        # 频率建议 20Hz 以上，以满足 OFFBOARD 模式的心跳要求
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            self.publish_setpoint()
            rate.sleep()

if __name__ == "__main__":
    try:
        controller = YawController()
        controller.run()
    except rospy.ROSInterruptException:
        pass