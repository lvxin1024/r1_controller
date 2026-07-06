#include "../include/r1_controller/r1_controller.hpp"

R1ChassisController::R1ChassisController(const rclcpp::NodeOptions &options)
    : Node("r1_controller", options) {
    
    // 1. 订阅 SBUS
    sbus_sub_ = this->create_subscription<custom_msgs::msg::ReadSBUSRC>(
        "sbus/read", rclcpp::SensorDataQoS(),
        std::bind(&R1ChassisController::sbus_callback, this, std::placeholders::_1));

    // 2. 订阅 丝杆状态 (motor1)
    screw_sub_ = this->create_subscription<custom_msgs::msg::ReadDJIMotor>(
        "screw/read", rclcpp::SensorDataQoS(),
        std::bind(&R1ChassisController::screw_status_callback, this, std::placeholders::_1));

    // 3. 发布 底盘命令
    chassis_cmd_pub_ = this->create_publisher<chassis_controllers::msg::ChassisControl>(
        "chassis_command", rclcpp::SensorDataQoS());

    // 4. 发布 丝杆命令
    screw_pub_ = this->create_publisher<custom_msgs::msg::WriteDJIMotor>(
        "screw/write", rclcpp::SensorDataQoS());

    control_timer_ = this->create_wall_timer(2ms, std::bind(&R1ChassisController::control_loop, this));
    
    RCLCPP_INFO(this->get_logger(), "R1 Controller initialized. Waiting for RC...");
}

void R1ChassisController::sbus_callback(const custom_msgs::msg::ReadSBUSRC::SharedPtr msg) {
    sbus_msg_ = *msg;
    rc_received_ = true;
}

void R1ChassisController::screw_status_callback(const custom_msgs::msg::ReadDJIMotor::SharedPtr msg) {
    screw_status_ = *msg;
    // 解析编码器弧度
    double rad = (static_cast<double>(msg->motor1_ecd) / 8192.0) * 2.0 * M_PI + M_PI;
    update_screw_position(rad);
}

void R1ChassisController::update_screw_position(double position_rad) {
    screw_current_position_ = position_rad;
    const double delta = screw_current_position_ - screw_last_position_;
    if (delta < -M_PI) {
        screw_round_++;
    } else if (delta > M_PI) {
        screw_round_--;
    }
    screw_last_position_ = screw_current_position_;
}

// 获取当前丝杆长度，这里假设导程对应的映射比例（可根据实际机械参数修改最后乘的系数）
double R1ChassisController::get_screw_length() const {
    return (screw_round_ * 2. * M_PI + screw_current_position_ - screw_zero_position_) / (2. * M_PI) * 2.0; 
}

double R1ChassisController::map_rc(const uint16_t value, const double max_val) {
    double norm = (static_cast<double>(value) - 1024.0) / 660.0;
    if (std::abs(norm) < 0.05) return 0.0; // 死区
    norm = std::max(-1.0, std::min(1.0, norm));
    return norm * max_val;
}

void R1ChassisController::control_loop() {
    bool emergency_stop = sbus_msg_.fail_safe || !sbus_msg_.online || sbus_msg_.frame_lost || sbus_msg_.channels[4] > 1500;

    if (rc_received_ && !emergency_stop) {
        // 1. 底盘映射
        chassis_command_.emergency_stop = 0;
        chassis_command_.x_speed = -map_rc(sbus_msg_.channels[1], 3.0); // 前后
        chassis_command_.y_speed = -map_rc(sbus_msg_.channels[0], 3.0); // 左右
        chassis_command_.spin_speed = map_rc(sbus_msg_.channels[3], 3.14); // 旋转
        chassis_command_.power_limit = 100.0; // 底盘功率限制

        // 2. 丝杆状态机
        screw_command_.motor1_enable = 1;
        
        switch (screw_state_) {
            case INITIALIZING: {
                const int16_t initial_rpm_cmd = -500; // 负转速寻找下限位
                const int rpm_zero_threshold = 30;
                
                if (initializing_delay_counter_ < 1000) {
                    initializing_delay_counter_++;
                }

                if (!screw_initialized_) {
                    screw_command_.motor1_cmd = initial_rpm_cmd;
                    
                    // 延迟1000个tick后检测是否堵转（到底了）
                    if (initializing_delay_counter_ >= 1000 && std::abs(screw_status_.motor1_rpm) <= rpm_zero_threshold) {
                        screw_initialized_ = true;
                        screw_zero_position_ = screw_current_position_;
                        screw_round_ = 0;
                        screw_command_.motor1_cmd = 0;
                        screw_state_ = READY;
                        RCLCPP_INFO(this->get_logger(), "Screw Initialized successfully!");
                    }
                }

                //test only
                //screw_initialized_ = true;

                break;
            }
            case READY: {
                // 通道2控制升降
                const double delta = map_rc(sbus_msg_.channels[2], 0.05);
                
                screw_target_length_ += delta;
                screw_target_length_ = std::max(initial_screw_length_, std::min(screw_target_length_, max_screw_length_));

                // 外部位置环算出目标速度
                double current_length = get_screw_length();
                double target_speed = screw_position_pid_.calculate(current_length, screw_target_length_);
                
                screw_command_.motor1_cmd = static_cast<int16_t>(target_speed);
                break;
            }
        }
    } else {
        // 急停
        chassis_command_.emergency_stop = 1;
        chassis_command_.x_speed = 0.0;
        chassis_command_.y_speed = 0.0;
        chassis_command_.spin_speed = 0.0;

        screw_command_.motor1_enable = 0;
        screw_command_.motor1_cmd = 0;
        
        // 急停后重置丝杆状态，需要重新找零
        screw_state_ = INITIALIZING; 
        screw_initialized_ = false;
        initializing_delay_counter_ = 0;
    }

    chassis_cmd_pub_->publish(chassis_command_);
    screw_pub_->publish(screw_command_);
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<R1ChassisController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}