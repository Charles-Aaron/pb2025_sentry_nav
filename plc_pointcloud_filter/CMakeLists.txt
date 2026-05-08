cmake_minimum_required(VERSION 3.8)
project(plc_pointcloud_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)

# PCL相关设置
set(PCL_DEFINITIONS ${PCL_DEFINITIONS})
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# 添加可执行文件
add_executable(pointcloud_filter src/pointcloud_filter.cpp)
target_include_directories(pointcloud_filter PRIVATE
  ${PCL_INCLUDE_DIRS}
)

# 链接依赖
ament_target_dependencies(pointcloud_filter 
  rclcpp 
  sensor_msgs 
  pcl_conversions
)

# 链接PCL库
target_link_libraries(pointcloud_filter 
  ${PCL_LIBRARIES}
)

# 安装目标
install(TARGETS pointcloud_filter
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
