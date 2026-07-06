#ifndef R1_CONTROLLER_HPP
#define R1_CONTROLLER_HPP

#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <cmath>
#include <algorithm>

#include "chassis_controllers/msg/chassis_control.hpp"
#include "custom_msgs/msg/read_sbusrc.hpp"
#include "custom_msgs/msg/read_dji_motor.hpp"
#include "custom_msgs/msg/write_dji_motor.hpp"
#include "universal_utils/pid.hpp"

using namespace std::chrono_literals;

class R1ChassisController : public rclcpp::Node {
public:
    explicit R1ChassisController(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    custom_msgs::msg::ReadSBUSRC sbus_msg_;
    custom_msgs::msg::ReadDJIMotor screw_status_;
    custom_msgs::msg::WriteDJIMotor screw_command_;
    chassis_controllers::msg::ChassisControl chassis_command_;

    rclcpp::Subscription<custom_msgs::msg::ReadSBUSRC>::SharedPtr sbus_sub_;
    rclcpp::Subscription<custom_msgs::msg::ReadDJIMotor>::SharedPtr screw_sub_;
    rclcpp::Publisher<chassis_controllers::msg::ChassisControl>::SharedPtr chassis_cmd_pub_;
    rclcpp::Publisher<custom_msgs::msg::WriteDJIMotor>::SharedPtr screw_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    bool rc_received_{false};
    bool screw_initialized_{false}; // 用于标记是否已经记录了开机零点

    double screw_zero_position_{0.0};
    double screw_last_position_{0.0};
    double screw_current_position_{0.0};
    int32_t screw_round_{0};

    double screw_target_length_{0.0}; 

    // 保守的 PID 参数：Kp = 1000 (误差1mm对应1000RPM)，输出限幅 5000 RPM
    aim::algorithm::pid::PID screw_position_pid_{1000.0, 0.0, 0.0, 5000.0, 0.0}; 

    void sbus_callback(const custom_msgs::msg::ReadSBUSRC::SharedPtr msg);
    void screw_status_callback(const custom_msgs::msg::ReadDJIMotor::SharedPtr msg);
    void control_loop();

    double get_screw_length() const;
    void update_screw_position(double position_rad);
    double map_rc(const uint16_t value, const double max_val);
};

#endif // R1_CONTROLLER_HPP