cmake_minimum_required(VERSION 3.0.2)
project(wall_distance) # 请确保这里是你的包名

# 查找编译所需的 Catkin 包和组件
# 你的所有 ROS 依赖都应该列在这里
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  livox_ros_driver2 # 确保添加了 livox_ros_driver2
)

# 查找非 ROS 的系统依赖
# Eigen 库用于高效的向量和矩阵操作，是处理点坐标的理想选择
#find_package(Eigen REQUIRED COMPONENTS Core) # 只需 Eigen 的 Core 模块

##################################################################################
## catkin_package()
## 这个宏是生成供其他包使用的 CMake 文件的关键，并定义了包的构建和安装行为。
## 如果你的包提供头文件或库，需要在这里声明。
##################################################################################
catkin_package(
  # INCLUDE_DIRS include # 如果你的包有自己的公共头文件，可以取消注释
  # LIBRARIES wall_distance_cpp # 如果你的包编译成一个库，可以取消注释
  CATKIN_DEPENDS roscpp std_msgs sensor_msgs livox_ros_driver2 # 确保这里列出了所有 Catkin 依赖
)


##################################################################################
## 构建规则
##################################################################################

# 指定 C++ 编译器包含头文件的目录
# ${catkin_INCLUDE_DIRS} 包含了所有 Catkin 依赖包的头文件路径
# ${EIGEN_INCLUDE_DIRS} 包含了 Eigen 库的头文件路径 (通常是 /usr/include/eigen3)
include_directories(
  # include  如果你的项目有自定义的头文件目录，可以包含
  ${catkin_INCLUDE_DIRS}
)

# 声明需要编译的可执行文件
# 语法: add_executable(可执行文件名 源文件路径)
# 这里我们将 src/wall_distance_node.cpp 编译成一个名为 'wall_distance_node' 的可执行文件
add_executable(wall_distance src/wall_distance.cpp)

# 为可执行文件添加构建依赖项
# 这确保在构建 'wall_distance_node' 之前，所有其依赖的 ROS 消息和服务都已被生成
#  add_dependencies(wall_distance ${catkin_EXPORTED_TARGETS})


# 链接库
# 这是最关键的一步，将你的可执行文件与所有需要的库链接起来
# ${catkin_LIBRARIES} 包含了所有 Catkin 依赖包的库文件 (如 roscpp, std_msgs 等)
# ${EIGEN_LIBRARIES} 包含了 Eigen 库文件
target_link_libraries(wall_distance
  ${catkin_LIBRARIES}
)

# 安装可执行文件
# 这一步将编译生成的可执行文件复制到 'devel' 空间，
# 这样 rosrun 和其他 ROS 工具才能找到并运行它。
