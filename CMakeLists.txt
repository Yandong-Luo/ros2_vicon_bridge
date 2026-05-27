cmake_minimum_required(VERSION 3.10)
project(vicon_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread date_time system)

# --------------------------------------------------------------------------- #
# Build the Vicon DataStream SDK from source (vendored under vicon_sdk/).
# Mirrors the pattern used in go2_hardware_exp/example/go2_exp/CMakeLists.txt.
# --------------------------------------------------------------------------- #
set(VICON_SDK_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/vicon_sdk)
if(NOT EXISTS ${VICON_SDK_ROOT}/DataStream/ViconDataStreamSDK_CPP/DataStreamClient.h)
  message(FATAL_ERROR "vicon_sdk sources missing under ${VICON_SDK_ROOT}")
endif()

file(GLOB_RECURSE VICON_SDK_SOURCES "${VICON_SDK_ROOT}/**/**.cpp")
add_library(vicon_sdk STATIC ${VICON_SDK_SOURCES})
target_include_directories(vicon_sdk PUBLIC
  $<BUILD_INTERFACE:${VICON_SDK_ROOT}>
  $<BUILD_INTERFACE:${VICON_SDK_ROOT}/DataStream>
  ${Boost_INCLUDE_DIRS}
)
target_link_libraries(vicon_sdk PUBLIC ${Boost_LIBRARIES} pthread)
set_target_properties(vicon_sdk PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --------------------------------------------------------------------------- #
# Reusable C++ wrapper around the SDK.
# --------------------------------------------------------------------------- #
add_library(vicon_client STATIC src/vicon_client.cpp)
target_include_directories(vicon_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
)
target_link_libraries(vicon_client PUBLIC vicon_sdk)
set_target_properties(vicon_client PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --------------------------------------------------------------------------- #
# ROS2 bridge node.
# --------------------------------------------------------------------------- #
add_executable(vicon_bridge_node src/vicon_bridge_node.cpp)
target_link_libraries(vicon_bridge_node vicon_client)
ament_target_dependencies(vicon_bridge_node
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
)

install(TARGETS vicon_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

# Export the wrapper library so the waypoint follower can link against it.
install(TARGETS vicon_client vicon_sdk
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(vicon_client vicon_sdk)
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp geometry_msgs tf2 tf2_ros Eigen3 Boost)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
