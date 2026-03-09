#!/usr/bin/env python

import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import String
from pyzbar import pyzbar

class QRCodeReader:
    def __init__(self):
        self.image_sub = rospy.Subscriber("/usb_cam/image_raw", Image, self.image_callback, queue_size=1)
        self.qr_pub = rospy.Publisher("/qr_code_data", String, queue_size=10)
    
    def image_callback(self, image_msg):
        try:
            # Convert ROS Image message to OpenCV image using numpy
            color_image = np.frombuffer(image_msg.data, dtype=np.uint8).reshape(image_msg.height, image_msg.width, -1)
            color_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2RGB)  # Convert BGR to RGB

            # Resize the image
            color_image = cv2.resize(color_image, (640, 480))

        except Exception as e:
            rospy.logerr("Error converting image: %s", e)
            return

        # Detect and decode QR codes
        decoded_objects = pyzbar.decode(color_image)
        for obj in decoded_objects:
            self.qr_pub.publish(obj.data.decode('utf-8'))


def main():
    rospy.init_node('qr_code_reader', anonymous=True)
    qr_code_reader = QRCodeReader()
    try:
        rospy.spin()
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down")
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()

