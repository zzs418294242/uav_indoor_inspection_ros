cmake_minimum_required(VERSION 3.0.2)
project(qgccontrol)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(qgccontrol src/qgccontrol.cpp)
target_link_libraries(qgccontrol ${catkin_LIBRARIES})

