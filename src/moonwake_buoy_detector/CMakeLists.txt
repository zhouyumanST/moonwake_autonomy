cmake_minimum_required(VERSION 3.8)
project(moonwake_buoy_detector)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d videoio highgui imgcodecs)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BuoyCandidate.msg"
  "msg/BuoyDetections.msg"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(buoy_typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(buoy_detection_core src/buoy_detection.cpp)
target_include_directories(buoy_detection_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(buoy_detection_core PUBLIC ${OpenCV_LIBS})

add_executable(buoy_detector src/buoy_detector.cpp)
ament_target_dependencies(buoy_detector rclcpp)
target_link_libraries(buoy_detector buoy_detection_core)

add_executable(video_image_publisher src/video_image_publisher.cpp)
ament_target_dependencies(video_image_publisher rclcpp rcl_interfaces sensor_msgs std_msgs cv_bridge)
target_link_libraries(video_image_publisher buoy_detection_core)

add_executable(buoy_image_listener src/buoy_image_listener.cpp)
ament_target_dependencies(buoy_image_listener rclcpp rcl_interfaces sensor_msgs std_msgs cv_bridge)
target_link_libraries(buoy_image_listener buoy_detection_core "${buoy_typesupport}")

install(TARGETS buoy_detector video_image_publisher buoy_image_listener
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS buoy_detection_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch failure_samples DESTINATION share/${PROJECT_NAME})
install(FILES README.md STUDY_NOTES.md VERIFICATION.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/check_ros_pipeline.py tools/review_failures.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(core_smoke_test test/core_smoke_test.cpp)
  target_link_libraries(core_smoke_test buoy_detection_core)
  add_test(NAME core_smoke COMMAND core_smoke_test)
endif()
ament_export_include_directories(include)
ament_export_libraries(buoy_detection_core)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
