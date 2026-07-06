cmake_minimum_required(VERSION 3.8)
project(r1_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(custom_msgs REQUIRED)
find_package(chassis_controllers REQUIRED)
find_package(universal_utils REQUIRED)

# 1. 声明可执行文件目标
add_executable(r1_controller_node src/r1_controller.cpp)

target_include_directories(r1_controller_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)


# 3. 绑定 ROS 2 依赖包
ament_target_dependencies(r1_controller_node 
  rclcpp 
  custom_msgs 
  chassis_controllers 
  universal_utils
)

# 4. 安装规则
install(TARGETS r1_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()