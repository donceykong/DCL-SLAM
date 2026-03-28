cmake_minimum_required(VERSION 3.8)
project(dcl_slam)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(Boost REQUIRED COMPONENTS filesystem system thread)
find_package(PCL REQUIRED)
find_package(OpenMP REQUIRED)
find_package(OpenCV REQUIRED)
find_package(GTSAM REQUIRED)
find_package(libnabo REQUIRED)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LoopInfo.msg"
  "msg/GlobalDescriptor.msg"
  "msg/NeighborEstimate.msg"
  DEPENDENCIES geometry_msgs std_msgs nav_msgs sensor_msgs
)

set(dependencies
  rclcpp
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_eigen
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  pcl_conversions
  pcl_ros
)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
  /opt/ros/jazzy/include
)

link_directories(
  ${PCL_LIBRARY_DIRS}
  ${OpenCV_LIBRARY_DIRS}
)

add_library(dcl_slam_lib
  src/paramsServer.cpp
  src/distributedMappingBasis.cpp
  src/distributedMapping.cpp
  src/distributedMappingVisualization.cpp
  src/distributedLoopClosure.cpp
  src/scanContextDescriptor.cpp
  src/lidarIrisDescriptor.cpp
  src/m2dpDescriptor.cpp
)
ament_target_dependencies(dcl_slam_lib ${dependencies})
target_link_libraries(dcl_slam_lib
  gtsam
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${OpenMP_CXX_FLAGS}
  libnabo::nabo
  glog
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(dcl_slam_lib "${cpp_typesupport_target}")

add_executable(loop_visualization_node src/loopVisualizationNode.cpp)
ament_target_dependencies(loop_visualization_node ${dependencies})
target_link_libraries(loop_visualization_node dcl_slam_lib gtsam ${PCL_LIBRARIES})
target_link_libraries(loop_visualization_node "${cpp_typesupport_target}")

install(TARGETS dcl_slam_lib loop_visualization_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py"
)
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)
ament_export_include_directories(include)
ament_export_libraries(dcl_slam_lib)
ament_export_dependencies(${dependencies})
ament_package()
