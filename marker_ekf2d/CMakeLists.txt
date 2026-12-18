cmake_minimum_required(VERSION 3.28)
project(marker_ekf2d)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(marker_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(ekf2d_node SHARED
  src/ekf2d_node.cpp
  src/ekf2d.cpp
)
target_include_directories(ekf2d_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ekf2d_node PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${marker_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS}
  Eigen3::Eigen
)

rclcpp_components_register_node(ekf2d_node PLUGIN "marker_ekf2d::EKF2DNode" EXECUTABLE ekf2D)

install(DIRECTORY include
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# config without config/rosbag (named one by one, an EXCLUDE pattern is ignored by colcon --symlink-install)
install(DIRECTORY config/marker_server config/rviz config/selfloc
  DESTINATION share/${PROJECT_NAME}/config
)

# the bags are large and not in git: share/<package>/config/rosbag is a link to config/rosbag of the source,
# so demo.launch.py downloads a missing bag into the source folder and it is kept after a rebuild
install(CODE "
  set(link \$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/rosbag)
  if(NOT IS_SYMLINK \${link})
    file(REMOVE_RECURSE \${link})
  endif()
  execute_process(COMMAND \${CMAKE_COMMAND} -E create_symlink ${CMAKE_CURRENT_SOURCE_DIR}/config/rosbag \${link})
")

install(TARGETS
  ekf2d_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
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
