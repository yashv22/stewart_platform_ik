#!/usr/bin/env python3

import rospy
import math
import sys

from geometry_msgs.msg import Twist


# ============================================================
# STEWART PLATFORM TRAJECTORY TESTER
#
# Commands:
#
#   python3 trajectory_tester_6dof.py heave
#   python3 trajectory_tester_6dof.py roll
#   python3 trajectory_tester_6dof.py pitch
#   python3 trajectory_tester_6dof.py yaw
#   python3 trajectory_tester_6dof.py xy
#   python3 trajectory_tester_6dof.py combined
#   python3 trajectory_tester_6dof.py ship
#   python3 trajectory_tester_6dof.py landing
#
# ============================================================


# ============================================================
# PARAMETERS
# ============================================================

RATE_HZ = 50

# Translation amplitudes [m]
X_AMPLITUDE = 0.025
Y_AMPLITUDE = 0.025
HEAVE_AMPLITUDE = 0.040

# Rotation amplitudes [rad]
ROLL_AMPLITUDE = math.radians(2.0)
PITCH_AMPLITUDE = math.radians(2.0)
YAW_AMPLITUDE = math.radians(1.0)


# ============================================================
# ROS
# ============================================================

rospy.init_node("stewart_6dof_trajectory_tester")

pub = rospy.Publisher(
    "/stewart/platform_twist",
    Twist,
    queue_size=1
)

rate = rospy.Rate(RATE_HZ)


# ============================================================
# PUBLISH POSE
# ============================================================

def publish_pose(x, y, z, roll, pitch, yaw):

    msg = Twist()

    msg.linear.x = x
    msg.linear.y = y
    msg.linear.z = z

    msg.angular.x = roll
    msg.angular.y = pitch
    msg.angular.z = yaw

    pub.publish(msg)


# ============================================================
# WAIT FOR IK
# ============================================================

def wait_for_subscriber():

    rospy.loginfo(
        "Waiting for Stewart IK on /stewart/platform_twist..."
    )

    while pub.get_num_connections() == 0:

        if rospy.is_shutdown():
            return

        rate.sleep()

    rospy.loginfo("Stewart IK connected.")


# ============================================================
# NEUTRAL
# ============================================================

def neutral():

    rospy.loginfo("Returning Stewart platform to neutral.")

    publish_pose(
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0
    )

    rospy.sleep(1.0)


# ============================================================
# HEAVE
# ============================================================

def heave():

    rospy.loginfo("Trajectory: HEAVE")

    f = 0.10
    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        z = HEAVE_AMPLITUDE * math.sin(
            2.0 * math.pi * f * t
        )

        publish_pose(
            0.0, 0.0, z,
            0.0, 0.0, 0.0
        )

        rate.sleep()


# ============================================================
# ROLL
# ============================================================

def roll():

    rospy.loginfo("Trajectory: ROLL")

    f = 0.10
    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        phi = ROLL_AMPLITUDE * math.sin(
            2.0 * math.pi * f * t
        )

        publish_pose(
            0.0, 0.0, 0.0,
            phi, 0.0, 0.0
        )

        rate.sleep()


# ============================================================
# PITCH
# ============================================================

def pitch():

    rospy.loginfo("Trajectory: PITCH")

    f = 0.10
    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        theta = PITCH_AMPLITUDE * math.sin(
            2.0 * math.pi * f * t
        )

        publish_pose(
            0.0, 0.0, 0.0,
            0.0, theta, 0.0
        )

        rate.sleep()


# ============================================================
# YAW
# ============================================================

def yaw():

    rospy.loginfo("Trajectory: YAW")

    f = 0.10
    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        psi = YAW_AMPLITUDE * math.sin(
            2.0 * math.pi * f * t
        )

        publish_pose(
            0.0, 0.0, 0.0,
            0.0, 0.0, psi
        )

        rate.sleep()


# ============================================================
# X-Y TRANSLATION
# ============================================================

def xy():

    rospy.loginfo("Trajectory: XY MOTION")

    f = 0.08
    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        x = X_AMPLITUDE * math.sin(
            2.0 * math.pi * f * t
        )

        y = Y_AMPLITUDE * math.cos(
            2.0 * math.pi * f * t
        )

        publish_pose(
            x, y, 0.0,
            0.0, 0.0, 0.0
        )

        rate.sleep()


# ============================================================
# COMBINED 6-DOF MOTION
# ============================================================

def combined():

    rospy.loginfo("Trajectory: COMBINED 6-DOF")

    f_x = 0.05
    f_y = 0.05
    f_z = 0.08

    f_roll = 0.07
    f_pitch = 0.06
    f_yaw = 0.04

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        x = X_AMPLITUDE * math.sin(
            2.0 * math.pi * f_x * t
        )

        y = Y_AMPLITUDE * math.cos(
            2.0 * math.pi * f_y * t
        )

        z = HEAVE_AMPLITUDE * math.sin(
            2.0 * math.pi * f_z * t
        )

        roll_angle = ROLL_AMPLITUDE * math.sin(
            2.0 * math.pi * f_roll * t
        )

        pitch_angle = PITCH_AMPLITUDE * math.sin(
            2.0 * math.pi * f_pitch * t
        )

        yaw_angle = YAW_AMPLITUDE * math.sin(
            2.0 * math.pi * f_yaw * t
        )

        publish_pose(
            x,
            y,
            z,
            roll_angle,
            pitch_angle,
            yaw_angle
        )

        rate.sleep()


# ============================================================
# MOVING SHIP / DECK MOTION
# ============================================================

def ship():

    rospy.loginfo("Trajectory: MOVING SHIP DECK")

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        # Vertical deck motion
        z = 0.040 * math.sin(
            2.0 * math.pi * 0.10 * t
        )

        # Longitudinal motion
        x = 0.020 * math.sin(
            2.0 * math.pi * 0.05 * t
        )

        # Lateral motion
        y = 0.020 * math.cos(
            2.0 * math.pi * 0.05 * t
        )

        # Deck roll
        roll_angle = math.radians(2.0) * math.sin(
            2.0 * math.pi * 0.07 * t
        )

        # Deck pitch
        pitch_angle = math.radians(2.0) * math.sin(
            2.0 * math.pi * 0.06 * t
        )

        # Deck yaw
        yaw_angle = math.radians(1.0) * math.sin(
            2.0 * math.pi * 0.04 * t
        )

        publish_pose(
            x,
            y,
            z,
            roll_angle,
            pitch_angle,
            yaw_angle
        )

        rate.sleep()


# ============================================================
# DRONE LANDING TEST
# ============================================================

def landing():

    rospy.loginfo("======================================")
    rospy.loginfo("DRONE LANDING / MOVING-DECK TEST")
    rospy.loginfo("======================================")

    rospy.loginfo(
        "The Stewart platform represents the moving"
        " landing deck."
    )

    rospy.loginfo(
        "Motion consists of coupled heave, translation,"
        " roll, pitch and yaw."
    )

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        # ----------------------------------------------------
        # Low-frequency ship/deck translation
        # ----------------------------------------------------

        x = 0.015 * math.sin(
            2.0 * math.pi * 0.035 * t
        )

        y = 0.015 * math.cos(
            2.0 * math.pi * 0.040 * t
        )

        # ----------------------------------------------------
        # Heave
        # ----------------------------------------------------

        z = 0.030 * math.sin(
            2.0 * math.pi * 0.08 * t
        )

        # ----------------------------------------------------
        # Roll
        # ----------------------------------------------------

        roll_angle = math.radians(1.5) * math.sin(
            2.0 * math.pi * 0.055 * t
        )

        # ----------------------------------------------------
        # Pitch
        # ----------------------------------------------------

        pitch_angle = math.radians(1.5) * math.sin(
            2.0 * math.pi * 0.045 * t
        )

        # ----------------------------------------------------
        # Yaw
        # ----------------------------------------------------

        yaw_angle = math.radians(0.75) * math.sin(
            2.0 * math.pi * 0.025 * t
        )

        publish_pose(
            x,
            y,
            z,
            roll_angle,
            pitch_angle,
            yaw_angle
        )

        rate.sleep()


# ============================================================
# MAIN
# ============================================================

def main():

    wait_for_subscriber()

    neutral()

    if len(sys.argv) < 2:

        print("")
        print("==========================================")
        print(" Stewart Platform 6-DOF Trajectory Tester")
        print("==========================================")
        print("")
        print("Usage:")
        print("")
        print("  python3 trajectory_tester_6dof.py heave")
        print("  python3 trajectory_tester_6dof.py roll")
        print("  python3 trajectory_tester_6dof.py pitch")
        print("  python3 trajectory_tester_6dof.py yaw")
        print("  python3 trajectory_tester_6dof.py xy")
        print("  python3 trajectory_tester_6dof.py combined")
        print("  python3 trajectory_tester_6dof.py ship")
        print("  python3 trajectory_tester_6dof.py landing")
        print("")

        return

    trajectory = sys.argv[1].lower()

    try:

        if trajectory == "heave":
            heave()

        elif trajectory == "roll":
            roll()

        elif trajectory == "pitch":
            pitch()

        elif trajectory == "yaw":
            yaw()

        elif trajectory == "xy":
            xy()

        elif trajectory == "combined":
            combined()

        elif trajectory == "ship":
            ship()

        elif trajectory == "landing":
            landing()

        else:

            rospy.logerr(
                "Unknown trajectory: %s",
                trajectory
            )

    except rospy.ROSInterruptException:
        pass

    finally:

        neutral()

        rospy.loginfo(
            "Trajectory stopped. Platform returned to neutral."
        )


if __name__ == "__main__":
    main()
