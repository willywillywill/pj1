#!/usr/bin/env python3

import math

import rospy
from ackermann_msgs.msg import AckermannDriveStamped
from Rosmaster_Lib import Rosmaster
from std_msgs.msg import Int32



class RosmasterDriver:
    def __init__(self, bot):
        self.bot = bot

        self.publish_rate = rospy.get_param("~publish_rate", 10.0)

        self.max_speed = 999
        self.beep_state = False

        self.speed_limit = {
            30: 0.83,  # X 3
            40: 1.11,  # Y 4
            50: 1.39,  # B 1
        }

        self.cmd_sub = rospy.Subscriber(
            "/ackermann_cmd",
            AckermannDriveStamped,
            self.command_callback,
            queue_size=10,
        )

        self.beep_sub = rospy.Subscriber(
            "/speed_sign/speed_limit",
            Int32,
            self.beep_callback,
            queue_size=10,
        )

        rospy.on_shutdown(self.shutdown)

    def command_callback(self, msg):
        speed = msg.drive.speed
        steering_angle = msg.drive.steering_angle

        try:
            self.bot.set_car_motion(speed, 0.0, steering_angle)
        except Exception as exc:
            rospy.logerr_throttle(
                2.0,
                "rosmaster_driver -> motor command failed: %s",
                str(exc),
            )

    def beep_callback(self, msg):
        if msg.data not in self.speed_limit:
            return
        try:
            #print("rosmaster_driver -> speed limit received: %d" % msg.data)
            self.max_speed = self.speed_limit[msg.data]
        except Exception as exc:
            rospy.logerr_throttle(
                2.0,
                "rosmaster_driver -> beep command failed: %s",
                str(exc),
            )

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        rospy.loginfo("rosmaster_driver -> started")

        while not rospy.is_shutdown():

            try:
                vx, _, vz = self.bot.get_motion_data()
            except Exception as exc:
                rospy.logerr("rosmaster_driver -> serial read failed: %s", str(exc))
                rospy.signal_shutdown("Rosmaster serial connection lost")
                break

            self.beep_state = abs(vx) > self.max_speed
            self.bot.set_beep(self.beep_state)

            rospy.loginfo_throttle(
                1.0,
                "rosmaster_driver ->beep=%s max_speed=%.3f now_speed=%.3f",
                self.beep_state,
                self.max_speed,
                vx
            )

            rate.sleep()

    def shutdown(self):
        rospy.loginfo("rosmaster_driver -> stopping car")
        try:
            self.bot.set_car_motion(0.0, 0.0, 0.0)
        except Exception as exc:
            rospy.logwarn("rosmaster_driver -> stop command failed: %s", str(exc))


if __name__ == "__main__":
    rospy.init_node("rosmaster_driver")

    com_port = rospy.get_param("~com_port", "/dev/ttyUSB0")
    bot = None

    try:
        bot = Rosmaster(com=com_port)
        bot.create_receive_threading()

        driver = RosmasterDriver(bot)
        driver.run()
    except Exception as exc:
        rospy.logfatal("rosmaster_driver -> startup failed: %s", str(exc))
        if bot is not None:
            try:
                bot.set_car_motion(0.0, 0.0, 0.0)
            except Exception:
                pass