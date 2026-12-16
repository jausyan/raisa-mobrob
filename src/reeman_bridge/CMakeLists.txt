cmake_minimum_required(VERSION 3.8)
project(reeman_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(
  include
)

# every module lives in include/<name>_.hpp + utils/<name>_.cpp
set(projectLibSources
  utils/math_.cpp
  utils/http_.cpp
  utils/codec_.cpp
  utils/reeman_.cpp
  utils/map_.cpp
  utils/markers_.cpp
  utils/social_.cpp
  utils/nav_monitor_.cpp
  utils/waypoint_queue_.cpp
)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(CURL REQUIRED)
find_package(PNG REQUIRED)
find_package(nlohmann_json REQUIRED)

set(rosDeps rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs tf2_ros visualization_msgs)

# shared code, compiled once and linked into every executable and test
add_library(reeman_bridge_lib STATIC ${projectLibSources})
ament_target_dependencies(reeman_bridge_lib ${rosDeps})
target_link_libraries(reeman_bridge_lib CURL::libcurl PNG::PNG nlohmann_json::nlohmann_json)
target_include_directories(reeman_bridge_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# bridge = Reeman HTTP <-> ROS ; mission = what runs on top of it
set(bridgeExecutables reeman_bridge_node)
set(missionExecutables rviz_waypoints_node waypoint_runner_node social_supervisor_node)
foreach(exe ${bridgeExecutables})
  add_executable(${exe} src/bridge/${exe}.cpp)
  target_link_libraries(${exe} reeman_bridge_lib)
  ament_target_dependencies(${exe} ${rosDeps})
endforeach()
foreach(exe ${missionExecutables})
  add_executable(${exe} src/mission/${exe}.cpp)
  target_link_libraries(${exe} reeman_bridge_lib)
  ament_target_dependencies(${exe} ${rosDeps})
endforeach()

install(TARGETS
  ${bridgeExecutables}
  ${missionExecutables}
  DESTINATION lib/${PROJECT_NAME}
)

# other packages (raisa_control) link this library and reuse the headers
install(TARGETS reeman_bridge_lib EXPORT export_reeman_bridge ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)

install(PROGRAMS tools/mock_reeman.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t codec map social nav_monitor waypoint_queue base_cmd)
    ament_add_gtest(test_${t} test/test_${t}.cpp)
    target_link_libraries(test_${t} reeman_bridge_lib)
    ament_target_dependencies(test_${t} ${rosDeps})
  endforeach()
endif()

ament_export_targets(export_reeman_bridge HAS_LIBRARY_TARGET)
ament_export_dependencies(${rosDeps} CURL PNG nlohmann_json)
ament_package()
