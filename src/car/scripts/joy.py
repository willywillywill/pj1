#!/usr/bin/env python3

import rospy
import math
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from sensor_msgs.msg import JointState
from ackermann_msgs.msg import AckermannDriveStamped



class joy2ackermann:
    def __init__(self):
        self.linear_axis = rospy.get_param("~linear_axis", 1)
        self.angular_axis = rospy.get_param("~angular_axis", 2)
        self.publish_rate = rospy.get_param("~publish_rate", 20)

        self.max_vx = rospy.get_param("~max_x", 1.0)
        self.max_wz = rospy.get_param("~max_z", 3.0)
        self.max_axis_x = 1.0
        self.max_axis_z = 1.0


        self.joy_turn = [0.5, 1.39, 999, 0.83, 1.11] # A B _ X Y

        self.vx = 0
        self.wz = 0
    
        self.joy_sub = rospy.Subscriber(
            "/joy",
            Joy,
            self.joy_callback
        )

        self.ackermann_pub = rospy.Publisher(
            "/ackermann_cmd",
            AckermannDriveStamped,
            queue_size=10
        )

 

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            #print("cmd-> ", self.vx, self.wz)

            ackermann_msg = AckermannDriveStamped()
            ackermann_msg.header.stamp = rospy.Time.now()
            ackermann_msg.drive.speed = self.vx
            ackermann_msg.drive.steering_angle = self.wz
            self.ackermann_pub.publish(ackermann_msg)
            rate.sleep()
        

    def joy_callback(self, msg):
        for i in range(5):
            if msg.buttons[i] == 1:
                self.max_vx = self.joy_turn[i]
                break

        linear_input = msg.axes[self.linear_axis]
        angular_input = msg.axes[self.angular_axis]

        vx = abs(self.max_vx/self.max_axis_x)*linear_input
        if (vx > self.max_vx): vx = self.max_vx

        wz = abs(self.max_wz/self.max_axis_z)*angular_input
        if (wz > self.max_wz): wz = self.max_wz

        self.vx = vx
        self.wz = wz


if __name__ == "__main__":
    rospy.init_node("joy2ackermann")
    j2a = joy2ackermann()
    j2a.run()
    