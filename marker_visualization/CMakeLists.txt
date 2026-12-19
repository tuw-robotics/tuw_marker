cmake_minimum_required(VERSION 3.28)
project(marker_visualization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
# plot window (MathGL with FLTK, apt: libmgl-dev)
# The libraries are linked directly and not via the CMake targets of MathGL2Config: those list the
# development libraries MathGL was built with by absolute path (e.g. libltdl.so of libltdl-dev),
# which libmgl-dev does not install.
find_path(MGL_INCLUDE_DIR mgl2/mgl.h REQUIRED)
find_library(MGL_LIBRARY mgl REQUIRED)
find_library(MGL_FLTK_LIBRARY mgl-fltk REQUIRED)
find_package(FLTK REQUIRED)

# library name unique in the workspace, the component is loaded by name
add_library(marker_visualization_node SHARED
  src/viz_node.cpp
)
target_include_directories(marker_visualization_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(marker_visualization_node PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${geometry_msgs_TARGETS}
)
target_include_directories(marker_visualization_node PRIVATE ${MGL_INCLUDE_DIR} ${FLTK_INCLUDE_DIR})
target_link_libraries(marker_visualization_node PRIVATE
  ${MGL_FLTK_LIBRARY}
  ${MGL_LIBRARY}
  ${FLTK_LIBRARIES}
)

rclcpp_components_register_node(marker_visualization_node PLUGIN "marker_visualization::VizNode" EXECUTABLE viz)

install(DIRECTORY include
  DESTINATION include
)

install(TARGETS
  marker_visualization_node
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
