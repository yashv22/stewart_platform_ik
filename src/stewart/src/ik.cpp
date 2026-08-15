#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Float32MultiArray.h>

#include <Eigen/Dense>
#include <cmath>
#include <array>
#include <algorithm>

class StewartIK
{
public:

    StewartIK()
    {
        // ============================================================
        // BASE ATTACHMENT POINTS
        // Taken from the Gazebo SDF model
        // ============================================================

        base_points = {{
            Eigen::Vector3d(-0.1009411384,  0.7998817954, 0.25),
            Eigen::Vector3d( 0.1006153011,  0.7999228470, 0.25),
            Eigen::Vector3d( 0.7429993435, -0.3129728033, 0.25),
            Eigen::Vector3d( 0.6421510948, -0.4874853551, 0.25),
            Eigen::Vector3d(-0.6433227791, -0.4859380639, 0.25),
            Eigen::Vector3d(-0.7437506238, -0.3111832413, 0.25)
        }};

        // ============================================================
        // PLATFORM ATTACHMENT POINTS
        //
        // Expressed relative to platform centre.
        //
        // Platform centre:
        //       (0, 0, 2.125)
        //
        // Top ball height:
        //       2.075
        //
        // Therefore relative z = -0.05
        // ============================================================

        top_points = {{
            Eigen::Vector3d(-0.6423496169,  0.4872237367, -0.050),
            Eigen::Vector3d( 0.6421510948,  0.4874853551, -0.050),
            Eigen::Vector3d( 0.7429993435,  0.3129728033, -0.050),
            Eigen::Vector3d( 0.1004670679, -0.7999414780, -0.050),
            Eigen::Vector3d(-0.1010893605, -0.7998630765, -0.050),
            Eigen::Vector3d(-0.7431267702,  0.3126701192, -0.050)
        }};

        // ============================================================
        // ACTUATOR CALIBRATION
        //
        // Your working Gazebo model has been operating around q = 1 m.
        //
        // We therefore use the experimentally validated neutral
        // actuator position as the reference.
        // ============================================================

        neutral_q = {{
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0
        }};

        max_q = 1.92911979987;

        // ============================================================
        // ROS
        // ============================================================

        pub = nh.advertise<std_msgs::Float32MultiArray>(
            "/stewart/position_cmd", 10);

        sub = nh.subscribe(
            "/stewart/platform_twist",
            10,
            &StewartIK::callback,
            this);

        ROS_INFO("==============================================");
        ROS_INFO("      Stewart Platform Geometric IK");
        ROS_INFO("==============================================");
        ROS_INFO("Base/platform geometry loaded.");
        ROS_INFO("Actuator neutral position = 1.0 m");
        ROS_INFO("Maximum actuator position = %.4f m", max_q);
    }

private:

    ros::NodeHandle nh;
    ros::Publisher pub;
    ros::Subscriber sub;

    std::array<Eigen::Vector3d,6> base_points;
    std::array<Eigen::Vector3d,6> top_points;

    std::array<double,6> neutral_q;

    double max_q;

    // ============================================================
    // Rotation matrix
    //
    // R = Rz * Ry * Rx
    // ============================================================

    Eigen::Matrix3d rotation(
        double roll,
        double pitch,
        double yaw)
    {
        Eigen::AngleAxisd Rx(
            roll,
            Eigen::Vector3d::UnitX());

        Eigen::AngleAxisd Ry(
            pitch,
            Eigen::Vector3d::UnitY());

        Eigen::AngleAxisd Rz(
            yaw,
            Eigen::Vector3d::UnitZ());

        return (Rz * Ry * Rx).toRotationMatrix();
    }

    // ============================================================
    // Geometric Stewart-platform inverse kinematics
    //
    // L_i = | p + R*b_i - a_i |
    //
    // where:
    //
    // a_i = base attachment point
    // b_i = platform attachment point
    // p   = platform translation
    // R   = platform rotation
    // ============================================================

    double calculate_leg_length(
        int i,
        const Eigen::Vector3d& position,
        const Eigen::Matrix3d& R)
    {
        Eigen::Vector3d top_position =
            position + R * top_points[i];

        Eigen::Vector3d leg_vector =
            top_position - base_points[i];

        return leg_vector.norm();
    }

    // ============================================================
    // Callback
    // ============================================================

    void callback(
        const geometry_msgs::Twist::ConstPtr& msg)
    {
        double x = msg->linear.x;
        double y = msg->linear.y;
        double z = msg->linear.z;

        double roll  = msg->angular.x;
        double pitch = msg->angular.y;
        double yaw   = msg->angular.z;

        // Platform centre at neutral z = 2.125 m
        Eigen::Vector3d position(
            x,
            y,
            2.125 + z);

        Eigen::Matrix3d R =
            rotation(roll, pitch, yaw);

        std_msgs::Float32MultiArray command;
        command.data.resize(6);

        bool valid = true;

        for (int i = 0; i < 6; ++i)
        {
            // --------------------------------------------------------
            // Geometric IK
            // --------------------------------------------------------

            double L =
                calculate_leg_length(
                    i,
                    position,
                    R);

            /*
             * The current SDF uses the prismatic joint coordinate
             * directly as the actuator extension.
             *
             * The geometric leg length is therefore converted to
             * the calibrated actuator coordinate using the neutral
             * reference.
             *
             * First-order local mapping:
             *
             *       q = q_neutral + (L - L_neutral)
             *
             * The neutral geometric length is calculated from the
             * actual model geometry.
             */

            double L_neutral =
                calculate_leg_length(
                    i,
                    Eigen::Vector3d(
                        0.0,
                        0.0,
                        2.125),
                    Eigen::Matrix3d::Identity());

            double q =
                neutral_q[i] +
                (L - L_neutral);

            // --------------------------------------------------------
            // Check actuator limits
            // --------------------------------------------------------

            if (q < 0.0 || q > max_q)
            {
                valid = false;
            }

            q = std::max(
                0.0,
                std::min(max_q, q));

            command.data[i] =
                static_cast<float>(q);
        }

        if (!valid)
        {
            ROS_WARN_THROTTLE(
                1.0,
                "Requested Stewart-platform pose exceeds actuator limits.");
        }

        pub.publish(command);
    }
};


int main(
    int argc,
    char** argv)
{
    ros::init(
        argc,
        argv,
        "ik");

    StewartIK ik;

    ros::spin();

    return 0;
}
