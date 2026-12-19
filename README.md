# tuw_marker

ROS 2 repository with messages to describe markers/fiducials and their detections, a server publishing a map of known markers, and an RViz2 plugin to visualize them.

| Package | Description |
|---|---|
| [tuw_marker](tuw_marker) | Metapackage (depends on all `marker_*` packages) and demos (Python only): marker map, ArUco detection and EKF self-localization on recorded bags of the real robot p1a, with RViz2; the bags are downloaded on demand |
| [marker_msgs](marker_msgs) | ROS 2 interfaces (`.msg`) for marker/fiducial detections and marker maps with covariances |
| [marker_server](marker_server) | Library and node that load known (landmark) markers from a YAML file and publish them as `MarkerWithCovarianceArray` on `marker/map` |
| [marker_rviz](marker_rviz) | RViz2 displays for `MarkerDetection`, `MarkerWithCovarianceStamped` and `MarkerWithCovarianceArray` |
| [marker_aruco_opencv](marker_aruco_opencv) | Node detecting ArUco markers in camera images with OpenCV, publishes them as `MarkerDetection` |
| [marker_ekf2d](marker_ekf2d) | EKF self-localization in 2D (node `ekf2D`) with odometry and the detections of known markers, publishes the pose and tf `map -> odom` |
| [marker_visualization](marker_visualization) | Node `viz` showing a pose with its uncertainty (e.g. of `marker_ekf2d`) in a MathGL window |

## Build

```bash
cd ~/ros2_ws/src
git clone -b lyrical https://github.com/tuw-robotics/tuw_marker.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to tuw_marker   # all packages, tuw_marker is the metapackage
```

## Demo

```bash
ros2 launch tuw_marker ekf2d_full_demo.launch.py
```

![Full demo in RViz2: marker map, ArUco detections, the robot at its EKF pose and the debug image of the detector](marker_ekf2d/res/screenshot_ekf2d_full_demo.png)

The full demo plays a recorded bag of the real robot p1a (downloaded on the first start) and runs the whole
pipeline: `aruco_detector` of [marker_aruco_opencv](marker_aruco_opencv) detects the markers in the camera image,
[marker_server](marker_server) publishes the known markers of the playground and `ekf2D` of
[marker_ekf2d](marker_ekf2d) localizes the robot with them. See [tuw_marker](tuw_marker/README.md#ekf2d_full_demolaunchpy)
for the details and the other demos:

```bash
ros2 launch tuw_marker server.launch.py         # marker map
ros2 launch tuw_marker aruco_opencv.launch.py   # ArUco detection on a camera bag
ros2 launch tuw_marker ekf2d.launch.py          # EKF self-localization on a bag with recorded detections
ros2 launch tuw_marker ekf2d_full_demo.launch.py   # ArUco detection + EKF on the raw camera bag
```

The RViz2 displays of [marker_rviz](marker_rviz) with demo messages:

```bash
ros2 run marker_rviz send_demo_msgs.py
rviz2 -d $(ros2 pkg prefix marker_rviz)/share/marker_rviz/config/rviz/demo.rviz
```

![RViz2 demo](marker_rviz/res/screenshot_rviz.jpg)

Publish a marker map from a YAML file (see [marker_server](marker_server/README.md) for the file format):

```bash
ros2 launch marker_server marker_map.launch.py markers_file:=/path/to/markers.yml
```

## License

BSD-3-Clause, see [LICENSE](LICENSE).
