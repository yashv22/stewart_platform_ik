#!/usr/bin/env python3

import rospy
import math
from std_msgs.msg import Float32MultiArray

rospy.init_node("smooth_stewart_test")

pub = rospy.Publisher(
    "/stewart/position_cmd",
    Float32MultiArray,
    queue_size=1
)

rate = rospy.Rate(50)

center = 1.0
amplitude = 0.05
frequency = 0.1

t0 = rospy.get_time()

while not rospy.is_shutdown():

    t = rospy.get_time() - t0

    position = center + amplitude * math.sin(
        2.0 * math.pi * frequency * t
    )

    msg = Float32MultiArray()
    msg.data = [position] * 6

    pub.publish(msg)

    rate.sleep()
