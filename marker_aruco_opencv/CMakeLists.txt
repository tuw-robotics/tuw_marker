cmake_minimum_required(VERSION 3.28)
project(marker_aruco_opencv)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(marker_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
# cv::aruco::ArucoDetector is part of objdetect since OpenCV 4.7, no opencv_contrib needed
find_package(OpenCV 4.7 REQUIRED COMPONENTS core imgcodecs calib3d objdetect)

# composable node detecting ArUco markers in camera images, publishes marker_msgs/MarkerDetection,
# also as executable: ros2 run marker_aruco_opencv aruco_detector
add_library(aruco_detector_node SHARED
  src/aruco_detector_node.cpp
)
target_include_directories(aruco_detector_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(aruco_detector_node PUBLIC
  ${marker_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  cv_bridge::cv_bridge
  ${OpenCV_LIBS}
)
rclcpp_components_register_node(aruco_detector_node PLUGIN "marker_aruco_opencv::ArucoDetectorNode" EXECUTABLE aruco_detector)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# the bags are large and not in git: share/<package>/rosbag is a link to the rosbag folder of the source,
# the bag of demo.launch.py has to be placed there (see README.md)
install(CODE "execute_process(COMMAND \${CMAKE_COMMAND} -E create_symlink
  ${CMAKE_CURRENT_SOURCE_DIR}/rosbag \$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/rosbag)")

install(TARGETS aruco_detector_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # code style: own uncrustify config (ament_code_style.cfg, 200 columns), headers parsed as C++
  set(ament_cmake_uncrustify_ADDITIONAL_ARGS CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/ament_code_style.cfg)
  set(ament_cmake_uncrustify_LANGUAGE C++)
  # cpplint is called below with the same line length as the uncrustify config
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(MAX_LINE_LENGTH 200)
endif()

ament_package()
