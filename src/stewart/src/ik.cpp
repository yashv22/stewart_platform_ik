#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Float32MultiArray.h>

#include <Eigen/Dense>
#include <cmath>
#include <array>
#include <vector>

class StewartIK
{
public:

    StewartIK()
    {
        // ------------------------------------------------------------
        // Base attachment points
        // ------------------------------------------------------------
        base_points = {{
            Eigen::Vector3d(-0.1009411384,  0.7998817954, 0.25),
            Eigen::Vector3d( 0.1006153011,  0.7999228470, 0.25),
            Eigen::Vector3d( 0.7429993435, -0.3129728033, 0.25),
            Eigen::Vector3d( 0.6421510948, -0.4874853551, 0.25),
            Eigen::Vector3d(-0.6433227791, -0.4859380639, 0.25),
            Eigen::Vector3d(-0.7437506238, -0.3111832413, 0.25)
        }};

        // ------------------------------------------------------------
        // Top attachment points
        // These are expressed relative to the platform centre.
        //
        // Platform centre = (0,0,2.125)
        // Top balls are at z = 2.075
        // ------------------------------------------------------------
        top_points = {{
            Eigen::Vector3d(-0.6423496169,  0.4872237367, -0.050),
            Eigen::Vector3d( 0.6421510948,  0.4874853551, -0.050),
            Eigen::Vector3d( 0.7429993435,  0.3129728033, -0.050),
            Eigen::Vector3d( 0.1004670679, -0.7999414780, -0.050),
            Eigen::Vector3d(-0.1010893605, -0.7998630765, -0.050),
            Eigen::Vector3d(-0.7431267702,  0.3126701192, -0.050)
        }};

        // ------------------------------------------------------------
        // Neutral actuator positions from the actual Gazebo model
        // ------------------------------------------------------------
        neutral_q = {{
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0
        }};

        // Maximum travel from SDF
        max_q = 1.92911979987;

        pub = nh.advertise<std_msgs::Float32MultiArray>(
            "/stewart/position_cmd", 10);

        sub = nh.subscribe(
            "/stewart/platform_twist",
            10,
            &StewartIK::callback,
            this);

        ROS_INFO("Stewart IK started.");
        ROS_INFO("Neutral actuator position = 0 m");
    }

private:

    ros::NodeHandle nh;
    ros::Publisher pub;
    ros::Subscriber sub;

    std::array<Eigen::Vector3d,6> base_points;
    std::array<Eigen::Vector3d,6> top_points;

    std::array<double,6> neutral_q;

    double max_q;

    Eigen::Matrix3d rotation(double roll,
                         double pitch,
                         double yaw)
    {
    Eigen::AngleAxisd Rx(roll,  Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd Ry(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rz(yaw,   Eigen::Vector3d::UnitZ());

    Eigen::Matrix3d R = (Rz * Ry * Rx).toRotationMatrix();

    return R;
    }

    void callback(const geometry_msgs::Twist::ConstPtr& msg)
    {
        /*
         * IMPORTANT:
         *
         * For now we use the commanded pose to determine the required
         * top attachment positions.
         *
         * The actuator command is the change from the neutral geometry.
         */

        double x = msg->linear.x;
        double y = msg->linear.y;
        double z = msg->linear.z;

        double roll  = msg->angular.x;
        double pitch = msg->angular.y;
        double yaw   = msg->angular.z;

        Eigen::Vector3d translation(x, y, 2.125 + z);

        Eigen::Matrix3d R = rotation(roll, pitch, yaw);

        std_msgs::Float32MultiArray command;
        command.data.resize(6);

        for (int i = 0; i < 6; ++i)
        {
            /*
             * Desired top-ball position in world coordinates.
             */
            Eigen::Vector3d desired_top =
                translation + R * top_points[i];

            /*
             * Vector from base attachment to desired top attachment.
             */
            Eigen::Vector3d leg =
                desired_top - base_points[i];

            /*
             * Length of the actuator/leg.
             */
            double L = leg.norm();

            /*
             * The SDF actuator has approximately 0 m position
             * at the neutral configuration.
             *
             * We therefore calculate displacement relative to
             * the neutral leg length.
             */
            Eigen::Vector3d neutral_leg =
                Eigen::Vector3d(
                    0.0,
                    0.0,
                    1.0
                );

            /*
             * At this stage the safest mapping is the change in
             * geometric leg length from the neutral configuration.
             *
             * Neutral geometric lengths are calculated once below.
             */
            double L0 = neutral_length(i);

            double q = L - L0;

            /*
             * Limit actuator command.
             */
            q = std::max(0.0, std::min(max_q, q));

            command.data[i] = static_cast<float>(q);
        }

        pub.publish(command);
    }

    double neutral_length(int i)
    {
        /*
         * Neutral platform pose:
         * centre = (0,0,2.125)
         * orientation = identity
         */
        Eigen::Vector3d platform_center(0.0, 0.0, 2.125);

        Eigen::Vector3d neutral_top =
            platform_center + top_points[i];

        return (neutral_top - base_points[i]).norm();
    }
};


int main(int argc, char** argv)
{
    ros::init(argc, argv, "ik");

    StewartIK ik;

    ros::spin();

    return 0;
}
