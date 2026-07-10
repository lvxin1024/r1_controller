#include "../include/r1_controller/r1_controller.hpp"

R1ChassisController::R1ChassisController(const rclcpp::NodeOptions &options)
    : Node("r1_controller", options) {
    
    sbus_sub_ = this->create_subscription<custom_msgs::msg::ReadSBUSRC>(
        "sbus/read", rclcpp::SensorDataQoS(),
        std::bind(&R1ChassisController::sbus_callback, this, std::placeholders::_1));

    screw_sub_ = this->create_subscription<custom_msgs::msg::ReadDJIMotor>(
        "screw/read", rclcpp::SensorDataQoS(),
        std::bind(&R1ChassisController::screw_status_callback, this, std::placeholders::_1));

    chassis_cmd_pub_ = this->create_publisher<chassis_controllers::msg::ChassisControl>(
        "chassis_command", 10);

    screw_pub_ = this->create_publisher<custom_msgs::msg::WriteDJIMotor>(
        "screw/write", 10);

    control_timer_ = this->create_wall_timer(2ms, std::bind(&R1ChassisController::control_loop, this));
    
    //RCLCPP_INFO(this->get_logger(), "R1 Controller initialized. Waiting for RC...");
}

void R1ChassisController::sbus_callback(const custom_msgs::msg::ReadSBUSRC::SharedPtr msg) {
    sbus_msg_ = *msg;
    rc_received_ = true;
}

void R1ChassisController::screw_status_callback(const custom_msgs::msg::ReadDJIMotor::SharedPtr msg) {
    screw_status_ = *msg;
    double rad = (static_cast<double>(msg->motor1_ecd) / 8192.0) * 2.0 * M_PI + M_PI;

    // 收到第一帧数据时，直接将其当前位置设为绝对零点
    if (!screw_initialized_) {
        screw_current_position_ = rad;
        screw_last_position_ = rad;
        screw_zero_position_ = rad;
        screw_round_ = 0;
        
        screw_target_length_ = 0.0; // 同步目标长度为 0
        screw_initialized_ = true;
        
        //RCLCPP_INFO(this->get_logger(), "Screw Initial Position Recorded as Zero Point.");
    } else {
        update_screw_position(rad);
    }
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

double R1ChassisController::get_screw_length() const {
    // 根据 2mm 导程解算长度
    return (screw_round_ * 2. * M_PI + screw_current_position_ - screw_zero_position_) / (2. * M_PI) * 2.0; 
}

double R1ChassisController::map_rc(const uint16_t value, const double max_val) {
    double norm = (static_cast<double>(value) - 1024.0) / 660.0;
    if (std::abs(norm) < 0.05) return 0.0; 
    norm = std::max(-1.0, std::min(1.0, norm));
    return norm * max_val;
}

void R1ChassisController::control_loop() {
    bool emergency_stop = true;
    if (rc_received_) {
        emergency_stop = sbus_msg_.fail_safe || !sbus_msg_.online || sbus_msg_.frame_lost || sbus_msg_.channels[4] > 1500;
    }

    static int debug_cnt = 0;
    if (++debug_cnt >= 500) {
        //RCLCPP_INFO(this->get_logger(), "RC Alive: %d | E-Stop: %d | Screw Length: %.2f mm", 
        //            rc_received_, emergency_stop, screw_initialized_ ? get_screw_length() : 0.0);
        debug_cnt = 0;
    }

    // 只有在接收到遥控器，没有急停，且丝杆记录了零位后才执行控制
    if (rc_received_ && !emergency_stop && screw_initialized_) {
        // 1. 底盘映射
        chassis_command_.emergency_stop = 0;
        chassis_command_.x_speed = -map_rc(sbus_msg_.channels[1], 3.0); 
        chassis_command_.y_speed = -map_rc(sbus_msg_.channels[0], 3.0); 
        chassis_command_.spin_speed = -map_rc(sbus_msg_.channels[3], 3.14); 
        chassis_command_.power_limit = 100.0; 

        // 2. 丝杆无绝对限位 PID 控制
        screw_command_.motor1_enable = 1;
        
        // 保守速度映射：摇杆推满时，每帧 2ms 增加 0.02mm（即 10mm/s 的期望速度）
        const double delta = map_rc(sbus_msg_.channels[2], 2.0);
        
        screw_target_length_ += delta;
        
        // 引入跟随窗口：目标领先/落后不超过 2mm，防止松手后依然“跑飞”
        double current_length = get_screw_length();
        double max_lead = 6.0; 
        screw_target_length_ = std::max(current_length - max_lead, 
                                        std::min(current_length + max_lead, screw_target_length_));

        // 解算目标 RPM
        double target_rpm = screw_position_pid_.calculate(current_length, screw_target_length_);
        
        // 保守限幅：最高转速卡在 5000 RPM 
        target_rpm = std::max(-5000.0, std::min(5000.0, target_rpm));

        screw_command_.motor1_cmd = static_cast<int16_t>(target_rpm);

    } else {
        // 急停逻辑：发送全 0
        chassis_command_.emergency_stop = 1;
        chassis_command_.x_speed = 0.0;
        chassis_command_.y_speed = 0.0;
        chassis_command_.spin_speed = 0.0;

        screw_command_.motor1_enable = 0;
        screw_command_.motor1_cmd = 0;
        
        // 急停期间咬住当前位置，解除急停时不抽搐
        if (screw_initialized_) {
            screw_target_length_ = get_screw_length();
        }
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