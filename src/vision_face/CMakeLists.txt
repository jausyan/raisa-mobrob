cmake_minimum_required(VERSION 3.10)
project(vision_face)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# system OpenCV (4.5.4 on the robot NUC and on the PC, both with GStreamer)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio calib3d objdetect)
message(STATUS "vision_face: OpenCV ${OpenCV_VERSION} (${OpenCV_DIR})")

# pure logic (no ROS): tracker, face pose, servo + lidar guard, Haar detector
add_library(vision_face_lib STATIC
  utils/face_tracker_.cpp
  utils/face_pose_.cpp
  utils/face_servo_.cpp utils/fast_servo_.cpp
  utils/pose_history_.cpp
  utils/face_detector_.cpp
  utils/vision_gate_.cpp
  utils/vision_order_.cpp
  utils/hand_trigger_.cpp
)
target_include_directories(vision_face_lib PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vision_face_lib ${OpenCV_LIBS})

add_executable(vision_face
  src/vision_face.cpp
  utils/vision_face_.cpp
)
ament_target_dependencies(vision_face rclcpp std_msgs geometry_msgs sensor_msgs)
target_include_directories(vision_face PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vision_face vision_face_lib ${OpenCV_LIBS})

install(TARGETS vision_face DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t face_tracker face_pose face_servo fast_servo face_detector pose_history vision_gate vision_order hand_trigger)
    ament_add_gtest(test_${t} test/test_${t}.cpp)
    target_link_libraries(test_${t} vision_face_lib)
  endforeach()
endif()

ament_package()
