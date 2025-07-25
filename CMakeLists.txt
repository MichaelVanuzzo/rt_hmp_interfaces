cmake_minimum_required(VERSION 3.8)
project(rt_hmp_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# ROS2 core dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Message type dependencies
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hiros_skeleton_msgs REQUIRED)

find_package(visualization_msgs REQUIRED) #TODO remove

# TF dependencies
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Python and third-party dependencies
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  # set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  # set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

set(msg_files
  "msg/HumanPose.msg"
  "msg/HumanPoseSeq.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(${PROJECT_NAME}_lib src/Utils.cpp include/rt_hmp_interfaces/Utils.h)
target_include_directories(${PROJECT_NAME}_lib PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include> ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_lib "${cpp_typesupport_target}")
ament_target_dependencies(${PROJECT_NAME}_lib rclcpp std_msgs std_srvs geometry_msgs tf2 tf2_ros tf2_geometry_msgs hiros_skeleton_msgs Python3 yaml-cpp Eigen3)

ament_export_targets(${PROJECT_NAME}_lib HAS_LIBRARY_TARGET)
ament_export_libraries(${PROJECT_NAME}_lib)
ament_export_include_directories(include)

add_executable(xsens2smpl
  src/main.cpp
  src/Xsens2Smpl.cpp
)

target_include_directories(xsens2smpl
  PRIVATE 
  include
  ${Python3_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(xsens2smpl 
  "${cpp_typesupport_target}"
  ${Python3_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
  pybind11::embed
  ${PROJECT_NAME}_lib
)
ament_target_dependencies(xsens2smpl rclcpp std_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs hiros_skeleton_msgs Python3 yaml-cpp Eigen3)

add_executable(xsens2smplCorrector
  src/mainCorrector.cpp
  src/Xsens2SmplCorrector.cpp
)

target_include_directories(xsens2smplCorrector
  PRIVATE 
  include
  ${Python3_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(xsens2smplCorrector 
  "${cpp_typesupport_target}"
  ${Python3_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
  pybind11::embed
  ${PROJECT_NAME}_lib
)
ament_target_dependencies(xsens2smplCorrector rclcpp std_msgs std_srvs geometry_msgs hiros_skeleton_msgs Python3 yaml-cpp Eigen3 visualization_msgs)

install(
  FILES include/rt_hmp_interfaces/Utils.h
  DESTINATION include/rt_hmp_interfaces
)

install(
  TARGETS ${PROJECT_NAME}_lib
  EXPORT ${PROJECT_NAME}_lib
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  TARGETS xsens2smpl xsens2smplCorrector
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime ament_cmake builtin_interfaces)

ament_package()
