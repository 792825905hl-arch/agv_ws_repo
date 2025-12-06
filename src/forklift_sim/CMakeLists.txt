cmake_minimum_required(VERSION 3.0.2)
project(forklift_sim)

# 1. 查找依赖包 (合并了你原有的依赖和转换器需要的依赖)
find_package(catkin REQUIRED COMPONENTS
  gazebo_plugins
  gazebo_ros
  geometry_msgs
  roscpp
  rospy
  sensor_msgs
  urdf
  xacro
  pcl_ros      # <--- 新增：点云转换必备库
)

# 2. 声明 Catkin 包
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES forklift_sim
   CATKIN_DEPENDS gazebo_plugins gazebo_ros geometry_msgs roscpp rospy sensor_msgs urdf xacro pcl_ros
#  DEPENDS system_lib
)

# 3. 包含头文件路径
include_directories(
  ${catkin_INCLUDE_DIRS}
)

# =========================================================
# 4. 新增：编译点云转换节点 (The Converter Node)
# =========================================================

# 编译 C++ 源代码 (请确保你的源码文件名叫 src/pc_converter.cpp)
# 如果你没改名，还是叫 converter.cpp，请把下面这行改一下
add_executable(pointcloud_converter src/pc_converter.cpp)

# 链接库 (把 ROS 和 PCL 的库连上去)
target_link_libraries(pointcloud_converter
  ${catkin_LIBRARIES}
)

# 安装到 bin 目录 (让 rosrun 能找到它)
install(TARGETS pointcloud_converter
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
