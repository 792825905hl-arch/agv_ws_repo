cmake_minimum_required(VERSION 2.8.3)
project(livox_laser_simulation)

# 1. 开启 C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-std=c++17)

# 2. 找包
find_package(catkin REQUIRED COMPONENTS roscpp tf)
find_package(gazebo REQUIRED)

# 3. 头文件
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
)

# 4. !!! 核心修复：强制添加 Gazebo 11 插件库的绝对路径 !!!
# 这行命令告诉编译器去这里找 RayPlugin
link_directories(
  ${GAZEBO_LIBRARY_DIRS}
  /usr/lib/x86_64-linux-gnu/gazebo-11/plugins
)

# 5. 声明包
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES livox_laser_simulation
  CATKIN_DEPENDS roscpp tf
)

# 6. 生成库
add_library(livox_laser_simulation SHARED 
  src/livox_points_plugin.cpp 
  src/livox_ode_multiray_shape.cpp
)

# 7. !!! 核心修复：显式链接 RayPlugin !!!
target_link_libraries(livox_laser_simulation 
  ${catkin_LIBRARIES} 
  ${GAZEBO_LIBRARIES}
  RayPlugin  # 只要上面的 link_directories 对了，这里就能找到了
)
