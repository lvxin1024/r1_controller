from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    r1_config = os.path.join(
        get_package_share_directory('r1_controller'),
        'config',
        'r1_controller_config.yaml'
    )

    # 底盘节点 (注意：前提是你已经把 dji_full_wheel_chassis_controller 里的 volleyball_msgs 改成了 chassis_controllers)
    full_wheel_controller = Node(
        package='chassis_controllers', 
        executable='dji_full_wheel_chassis_controller',
        name='dji_full_wheel_chassis_controller',
        output='screen',
        parameters=[{
            'chassis_cmd_read_topic': 'chassis_command',
            'steer_motor_write_topic': 'steer/write',
            'steer_motor_read_topic': 'steer/read',
            'wheel_motor_write_topic': 'wheel/write',
            'wheel_motor_read_topic': 'wheel/read',
            # 记得填入你的四个舵轮零位 ecd 值
            'front_left_ecd_zero': 4000,  
            'front_right_ecd_zero': 4000,
            'back_left_ecd_zero': 4000,
            'back_right_ecd_zero': 4000,

             # --- 3. 物理尺寸 (请根据 R1 实际情况修改) ---
            'wheel_radius': 0.060,  
            'chassis_radius': 0.438402, 
        }]
    )

    # R1 业务逻辑节点
    r1_controller = Node(
        package='r1_controller',
        executable='r1_controller_node',
        name='r1_controller',
        output='screen',
        parameters=[r1_config]
    )

    return LaunchDescription([
        full_wheel_controller,
        r1_controller
    ])