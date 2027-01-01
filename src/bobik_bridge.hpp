#ifndef BOBIK_DRIVER_HPP_
#define BOBIK_DRIVER_HPP_

#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"

class BobikBridge : public rclcpp::Node
{
public:
    BobikBridge();

private:
    std::shared_future<void> future_;
    std::promise<void> exit_signal_;
    std::thread zmq_read_thread_;
    void zmq_read_thread_func(const std::shared_future<void> &local_future);
    void send_to_zmq_topic(const char *topic, uint8_t *data, size_t size) const;
    void cmd_vel_torobot(const geometry_msgs::msg::Twist::SharedPtr msg) const;
    void caster_raw_fromrobot(const void *data_buffer) const;
    /**
     * @brief Calculate odometry from drive joint states.
     *
     * @param MsgCasterJointStates_t data
     * @return nav_msgs::msg::Odometry message
     */
    nav_msgs::msg::Odometry calculate_odom(std::vector<int16_t> *data) const;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel;
    rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr pub_raw_caster;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_states;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_scan;
    double scan_time_offset; // s added to the receive time of a scan (negative = measured earlier)
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr pub_mag;

    /**
     * @brief Keep track of drive ticks to accumulate
     * 
     */
    int fl_caster_wheel_joint;
    int fr_caster_wheel_joint;
    int r_caster_wheel_joint;
};

#endif