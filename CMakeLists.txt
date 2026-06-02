cmake_minimum_required(VERSION 3.10.2)
project(hhcm_bt_cpp_libs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_srvs REQUIRED)

find_package(behaviortree_cpp REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(as2_msgs)


###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_TF SHARED
    src/handlers/TF.cpp
    src/handlers/TFHandler.cpp
)
ament_target_dependencies(${PROJECT_NAME}_TF
    rclcpp
    tf2
    tf2_ros
    tf2_geometry_msgs
)
target_include_directories(${PROJECT_NAME}_TF
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)


add_library(${PROJECT_NAME}_TF_node SHARED
    src/nodes/TFNode.cpp
)
target_link_libraries(${PROJECT_NAME}_TF_node
    behaviortree_cpp::behaviortree_cpp
    ${PROJECT_NAME}_TF
)
target_include_directories(${PROJECT_NAME}_TF_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

add_library(${PROJECT_NAME}_AS2_behavior_client_takeoff_handler SHARED
    src/handlers/AS2BehaviorClientTakeoffHandler.cpp
)
ament_target_dependencies(${PROJECT_NAME}_AS2_behavior_client_takeoff_handler
    rclcpp
    rclcpp_action
    std_srvs
    as2_msgs
)
target_link_libraries(${PROJECT_NAME}_AS2_behavior_client_takeoff_handler
    behaviortree_cpp::behaviortree_cpp
)
target_include_directories(${PROJECT_NAME}_AS2_behavior_client_takeoff_handler
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
 

#############
## Install ##
#############

install(
  TARGETS
    ${PROJECT_NAME}_TF
    ${PROJECT_NAME}_TF_node
  EXPORT export_${PROJECT_NAME}
  DESTINATION lib
)

install(
  TARGETS
    ${PROJECT_NAME}_AS2_behavior_client_takeoff_handler
  EXPORT export_${PROJECT_NAME}
  DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY utils/
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY xml/
  DESTINATION share/${PROJECT_NAME}/xml
)


ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp tf2 tf2_ros tf2_geometry_msgs sensor_msgs geometry_msgs std_srvs)
ament_export_include_directories(include)

#############
## Linters ##
#############

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
