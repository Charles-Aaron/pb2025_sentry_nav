cmake_minimum_required(VERSION 3.8)
project(costmap_switch)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 添加可执行文件
add_executable(costmap_switch src/costmap_switch.cpp)

# 链接依赖
ament_target_dependencies(costmap_switch
  rclcpp
  nav2_msgs
  sensor_msgs
  tf2_ros
  tf2_geometry_msgs
)

# 安装目标
install(TARGETS costmap_switch
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 launch 和 config 目录
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
