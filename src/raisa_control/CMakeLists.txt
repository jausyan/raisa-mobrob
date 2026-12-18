cmake_minimum_required(VERSION 3.8)
project(raisa_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(
  include
)

# node class: include/raisa_controller_.hpp + src/testing/raisa_controller.cpp
# functions : include/<name>_.hpp + utils/<name>_.cpp
set(projectLibSources
  src/testing/raisa_controller.cpp
  utils/control_.cpp
  utils/vision_.cpp
  utils/fusion_.cpp
  utils/servo_.cpp
  utils/gesture_.cpp
  utils/mission_.cpp
  utils/missions_.cpp
)

find_package(ament_cmake REQUIRED)
find_package(reeman_bridge REQUIRED)     # math_.hpp, nav_monitor_.hpp ...
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nlohmann_json REQUIRED)

set(rosDeps rclcpp geometry_msgs sensor_msgs std_msgs std_srvs)

# shared mission code, compiled once and linked into every executable
add_library(raisa_control_lib STATIC ${projectLibSources})
ament_target_dependencies(raisa_control_lib ${rosDeps})
target_link_libraries(raisa_control_lib reeman_bridge::reeman_bridge_lib nlohmann_json::nlohmann_json)

# control = the mission (moveTo + centeringFace sequence), testing = moveTo to waypoint 0 only
set(missionExecutables control testing mission_server gesture_mission)
foreach(exe ${missionExecutables})
  add_executable(${exe} src/mission/${exe}.cpp)
  target_link_libraries(${exe} raisa_control_lib)
  ament_target_dependencies(${exe} ${rosDeps})
endforeach()

install(TARGETS ${missionExecutables} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t vision fusion servo center gesture mission missions)
    ament_add_gtest(test_${t} test/test_${t}.cpp)
    target_link_libraries(test_${t} raisa_control_lib)
    ament_target_dependencies(test_${t} ${rosDeps})
  endforeach()
endif()

ament_package()
