cmake_minimum_required(VERSION 3.0.2)
project(microuav2025)

add_compile_options(-std=c++17)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf
  mavros_msgs
  quadrotor_msgs
  yolov8_ros_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs tf mavros_msgs quadrotor_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# 动态库目录
link_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)

# 构建 microuav2025_api 静态库
add_library(microuav2025_api src/microuav2025_api.cpp)
target_link_libraries(microuav2025_api ${catkin_LIBRARIES})

# 编译主程序节点
add_executable(microuav2025_node src/microuav2025.cpp)
target_link_libraries(microuav2025_node
  microuav2025_api
  ${catkin_LIBRARIES}
  microuav2025_lib
)
