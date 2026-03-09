#!/usr/bin/env python

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge, CvBridgeError

class EllipseFittingNode:
    def __init__(self):
        # 初始化 ROS 节点
        rospy.init_node('ellipse_fitting_node', anonymous=True)

        # 定义 ROS 订阅器，订阅摄像头图像话题
        self.image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, self.image_callback, queue_size=1)
        
        # 定义 ROS 发布器，发布处理后的图像到视频流话题
        self.image_pub = rospy.Publisher("/processed_image", Image, queue_size=1)
        
        # CvBridge 用于转换 ROS 图像消息到 OpenCV 图像
        self.bridge = CvBridge()
    
    def image_callback(self, image_msg):
        try:
            # 将 ROS 图像消息转换为 OpenCV 图像
            cv_image = self.bridge.imgmsg_to_cv2(image_msg, "bgr8")
            
            # 处理图像（灰度转换、高斯模糊、自适应阈值化）
            image_gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)  # 转换为灰度图
            blurred_image = cv2.GaussianBlur(image_gray, (9, 9), 9)  # 高斯模糊
            adaptive_thresholded_image = cv2.adaptiveThreshold(
                blurred_image, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 11, 4
            )

            # 膨胀与腐蚀操作
            kernel = np.ones((3, 3), np.uint8)
            dilated_image = cv2.dilate(adaptive_thresholded_image, kernel, iterations=1)
            eroded_image = cv2.erode(dilated_image, kernel, iterations=3)
            
            # 提取轮廓
            contours, _ = cv2.findContours(eroded_image, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
            
            # 对每个轮廓拟合椭圆并绘制
            for contour in contours:
                if len(contour) >= 200:  # 至少需要200个点来拟合椭圆
                    try:
                        ellipse = cv2.fitEllipse(contour)
                        if ellipse[1][0] > 0 and ellipse[1][1] > 0:
                            major_axis, minor_axis = ellipse[1]
                            aspect_ratio = major_axis / minor_axis if minor_axis != 0 else float('inf')

                            # 设置一个阈值，过滤椭圆
                            if 1 < aspect_ratio < 3:  # 这里设定长短轴比在 1 到 3 之间为合理
                                cv2.ellipse(cv_image, ellipse, (0, 255, 0), 2)  # 绘制绿色椭圆边界
                    except cv2.error as e:
                        rospy.logerr(f"椭圆拟合失败: {e}")

            # 将处理后的图像发布到视频流话题
            try:
                processed_image_msg = self.bridge.cv2_to_imgmsg(cv_image, "bgr8")
                self.image_pub.publish(processed_image_msg)
            except CvBridgeError as e:
                rospy.logerr(f"图像发布失败: {e}")

        except CvBridgeError as e:
            rospy.logerr(f"图像转换失败: {e}")
            return

def main():
    # 创建并初始化 EllipseFittingNode 节点
    node = EllipseFittingNode()
    
    try:
        # 保持节点运行
        rospy.spin()
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down")
    
    # 清理 OpenCV 窗口
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()

