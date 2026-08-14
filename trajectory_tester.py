#!/usr/bin/env python3

import rospy
import math
import sys

from std_msgs.msg import Float32MultiArray


# ============================================================
# SETTINGS
# ============================================================

CENTER = 1.0          # nominal actuator position [m]

MIN_POS = 0.80        # safety limits
MAX_POS = 1.20

RATE = 50.0           # publishing frequency [Hz]


# ============================================================
# ROS SETUP
# ============================================================

rospy.init_node("stewart_trajectory_tester")

pub = rospy.Publisher(
    "/stewart/position_cmd",
    Float32MultiArray,
    queue_size=1
)

rate = rospy.Rate(RATE)


# ============================================================
# HELPER FUNCTIONS
# ============================================================

def clamp(x):
    return max(MIN_POS, min(MAX_POS, x))


def publish_positions(pos):
    pos = [clamp(x) for x in pos]

    msg = Float32MultiArray()
    msg.data = pos

    pub.publish(msg)


def neutral():
    publish_positions([CENTER] * 6)


def wait_for_subscriber():
    rospy.loginfo("Waiting for /stewart/position_cmd subscriber...")

    while pub.get_num_connections() == 0 and not rospy.is_shutdown():
        rate.sleep()

    rospy.loginfo("Gazebo controller connected.")


# ============================================================
# TRAJECTORIES
# ============================================================

def heave():
    """
    All six actuators move together.
    Pure vertical-type motion.
    """

    rospy.loginfo("Trajectory: HEAVE")

    amplitude = 0.05
    frequency = 0.10

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        z = CENTER + amplitude * math.sin(
            2.0 * math.pi * frequency * t
        )

        publish_positions([z] * 6)

        rate.sleep()


def x_motion():
    """
    Differential actuator motion.
    This is only a TEST pattern until actuator geometry
    is verified against the actual IK mapping.
    """

    rospy.loginfo("Trajectory: X TEST")

    amplitude = 0.03
    frequency = 0.10

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        d = amplitude * math.sin(
            2.0 * math.pi * frequency * t
        )

        positions = [
            CENTER + d,
            CENTER + d,
            CENTER - d,
            CENTER - d,
            CENTER + d,
            CENTER - d
        ]

        publish_positions(positions)

        rate.sleep()


def y_motion():
    """
    Differential actuator test pattern.
    """

    rospy.loginfo("Trajectory: Y TEST")

    amplitude = 0.03
    frequency = 0.10

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        d = amplitude * math.sin(
            2.0 * math.pi * frequency * t
        )

        positions = [
            CENTER + d,
            CENTER - d,
            CENTER - d,
            CENTER + d,
            CENTER + d,
            CENTER - d
        ]

        publish_positions(positions)

        rate.sleep()


def xy_circle():
    """
    Circular differential actuator pattern.
    """

    rospy.loginfo("Trajectory: XY CIRCLE")

    amplitude = 0.03
    frequency = 0.08

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        dx = amplitude * math.sin(
            2.0 * math.pi * frequency * t
        )

        dy = amplitude * math.cos(
            2.0 * math.pi * frequency * t
        )

        positions = [
            CENTER + dx + dy,
            CENTER + dx - dy,
            CENTER - dx - dy,
            CENTER - dx + dy,
            CENTER + dx,
            CENTER - dx
        ]

        publish_positions(positions)

        rate.sleep()


def combined():
    """
    Combined smooth trajectory.

    Small heave + differential motion.
    """

    rospy.loginfo("Trajectory: COMBINED")

    f_z = 0.08
    f_xy = 0.05

    A_z = 0.025
    A_xy = 0.02

    t0 = rospy.get_time()

    while not rospy.is_shutdown():

        t = rospy.get_time() - t0

        z = A_z * math.sin(
            2.0 * math.pi * f_z * t
        )

        x = A_xy * math.sin(
            2.0 * math.pi * f_xy * t
        )

        y = A_xy * math.cos(
            2.0 * math.pi * f_xy * t
        )

        positions = [
            CENTER + z + x + y,
            CENTER + z + x - y,
            CENTER + z - x - y,
            CENTER + z - x + y,
            CENTER + z + x,
            CENTER + z - x
        ]

        publish_positions(positions)

        rate.sleep()


def ramp():
    """
    Slow actuator ramp from 0.90 m to 1.10 m
    and back.
    """

    rospy.loginfo("Trajectory: RAMP")

    start = 0.90
    end = 1.10

    duration = 5.0

    while not rospy.is_shutdown():

        # Ramp up
        t0 = rospy.get_time()

        while not rospy.is_shutdown():

            t = rospy.get_time() - t0

            if t >= duration:
                break

            s = t / duration

            # smoothstep
            s = s * s * (3.0 - 2.0 * s)

            p = start + (end - start) * s

            publish_positions([p] * 6)

            rate.sleep()

        # Ramp down
        t0 = rospy.get_time()

        while not rospy.is_shutdown():

            t = rospy.get_time() - t0

            if t >= duration:
                break

            s = t / duration
            s = s * s * (3.0 - 2.0 * s)

            p = end + (start - end) * s

            publish_positions([p] * 6)

            rate.sleep()


def individual():
    """
    Move one actuator at a time.

    Useful for identifying the physical numbering
    of pistons.
    """

    rospy.loginfo("Trajectory: INDIVIDUAL ACTUATORS")

    amplitude = 0.04
    duration = 2.0

    while not rospy.is_shutdown():

        for i in range(6):

            if rospy.is_shutdown():
                break

            rospy.loginfo("Moving actuator %d", i + 1)

            # Move actuator up
            t0 = rospy.get_time()

            while not rospy.is_shutdown():

                t = rospy.get_time() - t0

                if t >= duration:
                    break

                s = t / duration
                s = s * s * (3.0 - 2.0 * s)

                p = CENTER + amplitude * s

                positions = [CENTER] * 6
                positions[i] = p

                publish_positions(positions)

                rate.sleep()

            # Return actuator
            t0 = rospy.get_time()

            while not rospy.is_shutdown():

                t = rospy.get_time() - t0

                if t >= duration:
                    break

                s = t / duration
                s = s * s * (3.0 - 2.0 * s)

                p = CENTER + amplitude * (1.0 - s)

                positions = [CENTER] * 6
                positions[i] = p

                publish_positions(positions)

                rate.sleep()


# ============================================================
# MAIN
# ============================================================

def main():

    wait_for_subscriber()

    neutral()

    rospy.sleep(1.0)

    if len(sys.argv) < 2:

        print("")
        print("Stewart Platform Trajectory Tester")
        print("-----------------------------------")
        print("Usage:")
        print("")
        print("  python3 trajectory_tester.py heave")
        print("  python3 trajectory_tester.py x")
        print("  python3 trajectory_tester.py y")
        print("  python3 trajectory_tester.py circle")
        print("  python3 trajectory_tester.py combined")
        print("  python3 trajectory_tester.py ramp")
        print("  python3 trajectory_tester.py individual")
        print("")
        return

    trajectory = sys.argv[1].lower()

    try:

        if trajectory == "heave":
            heave()

        elif trajectory == "x":
            x_motion()

        elif trajectory == "y":
            y_motion()

        elif trajectory == "circle":
            xy_circle()

        elif trajectory == "combined":
            combined()

        elif trajectory == "ramp":
            ramp()

        elif trajectory == "individual":
            individual()

        else:
            rospy.logerr("Unknown trajectory: %s", trajectory)

    except rospy.ROSInterruptException:
        pass

    finally:
        neutral()
        rospy.loginfo("Returned to neutral position.")


if __name__ == "__main__":
    main()
