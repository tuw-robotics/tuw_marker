# tuw_marker

ROS 2 repository with messages to describe markers/fiducials and their detections, a server publishing a map of known markers, and an RViz2 plugin to visualize them.

| Package | Description |
|---|---|
| [marker_msgs](marker_msgs) | ROS 2 interfaces (`.msg`) for marker/fiducial detections and marker maps with covariances |
| [marker_server](marker_server) | Library and node that load known (landmark) markers from a YAML file and publish them as `MarkerWithCovarianceArray` on `marker/map` |
| [marker_aruco_opencv](marker_aruco_opencv) | Node detecting ArUco markers in camera images with OpenCV, publishes them as `MarkerDetection` |
| [marker_ekf2d](marker_ekf2d) | EKF self-localization in 2D (node `ekf2D`) with odometry and the detections of known markers, publishes the pose and tf `map -> odom` |
| [marker_rviz_plugin](marker_rviz_plugin) | RViz2 displays for `MarkerDetection`, `MarkerWithCovarianceStamped` and `MarkerWithCovarianceArray` |

## Build

```bash
cd ~/ros2_ws/src
git clone -b lyrical https://github.com/tuw-robotics/tuw_marker.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to marker_server marker_rviz_plugin marker_aruco_opencv marker_ekf2d
```

## Demo

```bash
ros2 run marker_rviz_plugin send_demo_msgs.py
rviz2 -d $(ros2 pkg prefix marker_rviz_plugin)/share/marker_rviz_plugin/config/rviz/demo.rviz
```

![RViz2 demo](marker_rviz_plugin/res/screenshot_rviz.jpg)

Publish a marker map from a YAML file (see [marker_server](marker_server/README.md) for the file format):

```bash
ros2 launch marker_server marker_map.launch.py markers_file:=/path/to/markers.yml
```

## License

BSD-3-Clause, see [LICENSE](LICENSE).
