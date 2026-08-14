#!/usr/bin/env python3

import rospy
import numpy as np

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray
from gazebo_msgs.srv import GetLinkState
from tf.transformations import quaternion_matrix


class StewartIK:

    def __init__(self):

        rospy.init_node("ik_node")

        # ---------------------------------------------------------
        # Measured neutral Gazebo prismatic positions
        # ---------------------------------------------------------

        self.q0 = np.array([
            0.9967642696,
            0.9960464897,
            0.9963021563,
            1.0340191576,
            0.9954419350,
            0.9959304345
        ])

        # SDF limits
        self.q_min = 0.0
        self.q_max = 1.9291198

        # ---------------------------------------------------------
        # Gazebo service
        # ---------------------------------------------------------

        rospy.wait_for_service("/gazebo/get_link_state")

        self.get_link_state = rospy.ServiceProxy(
            "/gazebo/get_link_state",
            GetLinkState
        )

        # ---------------------------------------------------------
        # Obtain actual geometry from Gazebo
        # ---------------------------------------------------------

        self.A = []
        self.B = []

        # First get platform pose
        platform = self.get_link_state(
            "platform_link",
            "world"
        )

        platform_pos = np.array([
            platform.link_state.pose.position.x,
            platform.link_state.pose.position.y,
            platform.link_state.pose.position.z
        ])

        q = platform.link_state.pose.orientation

        T = quaternion_matrix([
            q.x, q.y, q.z, q.w
        ])

        R_platform = T[:3, :3]

        # ---------------------------------------------------------
        # Bottom and top attachment geometry
        # ---------------------------------------------------------

        for i in range(1, 7):

            bottom = self.get_link_state(
                "bottom_ball{}_link".format(i),
                "world"
            )

            top = self.get_link_state(
                "top_ball{}_link".format(i),
                "world"
            )

            # Bottom attachment point in world frame
            A_i = np.array([
                bottom.link_state.pose.position.x,
                bottom.link_state.pose.position.y,
                bottom.link_state.pose.position.z
            ])

            # Top attachment point in world frame
            B_world = np.array([
                top.link_state.pose.position.x,
                top.link_state.pose.position.y,
                top.link_state.pose.position.z
            ])

            # Convert top point to platform-local coordinates
            B_local = R_platform.T.dot(
                B_world - platform_pos
            )

            self.A.append(A_i)
            self.B.append(B_local)

        self.A = np.array(self.A)
        self.B = np.array(self.B)

        # ---------------------------------------------------------
        # Calculate neutral geometric leg lengths
        # ---------------------------------------------------------

        self.L0 = np.zeros(6)

        for i in range(6):

            B_world = (
                platform_pos +
                R_platform.dot(self.B[i])
            )

            leg = B_world - self.A[i]

            self.L0[i] = np.linalg.norm(leg)

        # ---------------------------------------------------------
        # ROS topics
        # ---------------------------------------------------------

        self.pub = rospy.Publisher(
            "/stewart/position_cmd",
            Float32MultiArray,
            queue_size=10
        )

        self.sub = rospy.Subscriber(
            "/stewart/platform_twist",
            Twist,
            self.callback,
            queue_size=10
        )

        rospy.loginfo("")
        rospy.loginfo("==============================================")
        rospy.loginfo("       STEWART PLATFORM GEOMETRIC IK")
        rospy.loginfo("==============================================")

        for i in range(6):
            rospy.loginfo(
                "Leg %d: q0 = %.6f   L0 = %.6f",
                i + 1,
                self.q0[i],
                self.L0[i]
            )

        rospy.loginfo("IK READY")
        rospy.loginfo("")

    # -------------------------------------------------------------
    # Rotation matrix
    # -------------------------------------------------------------

    def rotation_matrix(self, roll, pitch, yaw):

        cr = np.cos(roll)
        sr = np.sin(roll)

        cp = np.cos(pitch)
        sp = np.sin(pitch)

        cy = np.cos(yaw)
        sy = np.sin(yaw)

        Rx = np.array([
            [1, 0, 0],
            [0, cr, -sr],
            [0, sr, cr]
        ])

        Ry = np.array([
            [cp, 0, sp],
            [0, 1, 0],
            [-sp, 0, cp]
        ])

        Rz = np.array([
            [cy, -sy, 0],
            [sy, cy, 0],
            [0, 0, 1]
        ])

        return Rz.dot(Ry).dot(Rx)

    # -------------------------------------------------------------
    # IK
    # -------------------------------------------------------------

    def callback(self, msg):

        # Desired translation
        P = np.array([
            msg.linear.x,
            msg.linear.y,
            msg.linear.z
        ])

        # Desired rotation
        roll = msg.angular.x
        pitch = msg.angular.y
        yaw = msg.angular.z

        R = self.rotation_matrix(
            roll,
            pitch,
            yaw
        )

        q_cmd = np.zeros(6)

        for i in range(6):

            # Platform attachment point in desired world position
            B_world = P + R.dot(self.B[i])

            # Leg vector
            leg = B_world - self.A[i]

            # Required physical leg length
            L = np.linalg.norm(leg)

            # Convert physical length change
            # into Gazebo prismatic coordinate
            q_cmd[i] = self.q0[i] + (
                L - self.L0[i]
            )

        # ---------------------------------------------------------
        # Safety limits
        # ---------------------------------------------------------

        q_cmd = np.clip(
            q_cmd,
            self.q_min,
            self.q_max
        )

        # ---------------------------------------------------------
        # Publish
        # ---------------------------------------------------------

        msg_out = Float32MultiArray()
        msg_out.data = q_cmd.tolist()

        self.pub.publish(msg_out)


if __name__ == "__main__":

    try:
        StewartIK()
        rospy.spin()

    except rospy.ROSInterruptException:
        pass
