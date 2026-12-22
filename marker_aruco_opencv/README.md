# marker_aruco_opencv

Detects ArUco (and AprilTag) markers in camera images with OpenCV and publishes them as
`marker_msgs/MarkerDetection`, e.g. as input for `marker_ekf2d` or for the RViz2 displays of
[marker_rviz](../marker_rviz). Only `marker_msgs` are published (and on request a debug image): no tf,
no `aruco_opencv_msgs`. It uses `cv::aruco::ArucoDetector` of the OpenCV `objdetect` module (OpenCV >= 4.7, no
opencv_contrib).

## Demo

```bash
ros2 launch tuw_marker aruco_opencv.launch.py
```

![RViz2 with the detected markers in 3D, as overlay of the camera image and the debug image marker/image](res/screenshot_marker_aruco_opencv.png)

The demo (package [tuw_marker](../tuw_marker)) plays a camera bag of the real robot p1a and runs the detector with
[`config/marker_aruco_opencv/default.yml`](config/marker_aruco_opencv/default.yml) and rviz. The bag is downloaded on
the first start. See [tuw_marker](../tuw_marker/README.md#aruco_opencvlaunchpy) for the details.

## Node `aruco_detector`

```bash
ros2 run marker_aruco_opencv aruco_detector --ros-args -r image_raw:=camera/image_raw -r camera_info:=camera/camera_info
ros2 launch marker_aruco_opencv aruco_detector.launch.py
ros2 launch marker_aruco_opencv aruco_detector.launch.py namespace:=p1a image_compressed:=true use_sim_time:=true
ros2 launch marker_aruco_opencv aruco_detector.launch.py dictionary:=5X5_100 marker_size:=0.1
ros2 launch marker_aruco_opencv aruco_detector.launch.py publish_debug_image:=true
ros2 launch marker_aruco_opencv aruco_detector.launch.py open_debug_image:=true    # OpenCV window
```

Every image gives one `MarkerDetection` with the header of the image (stamp and camera frame), also if no marker
is visible. Each detected marker becomes a `marker_msgs/Marker` with its id (confidence 1.0) and its pose in the
camera (optical) frame; the z-axis of a marker points out of its face (OpenCV aruco convention). The pose is the
solution with the lowest reprojection error of `SOLVEPNP_IPPE_SQUARE` and `SOLVEPNP_ITERATIVE`. Images are skipped
until a `camera_info` with a focal length is received. `fov_horizontal` and `fov_vertical` are computed from
`camera_info` (pinhole model), `view_direction` is the identity, `type` is `aruco_<dictionary>`.

| Topic | Type | |
|---|---|---|
| `image_raw` | `sensor_msgs/Image` | subscribed if `image_compressed` is false |
| `image_raw/compressed` | `sensor_msgs/CompressedImage` | subscribed if `image_compressed` is true |
| `camera_info` | `sensor_msgs/CameraInfo` | subscribed, intrinsics and distortion |
| `marker/detection` | `marker_msgs/MarkerDetection` | published |
| `marker/image` | `sensor_msgs/Image` | published if `publish_debug_image` is true: the received image as `rgb8` with the detected markers (outline, id) and their pose (axes x red, y green, z blue, half the marker size long) drawn |

| Parameter (startup only) | Default | |
|---|---|---|
| `dictionary` | `4X4_50` | `4X4_50` ... `7X7_1000`, `ARUCO_ORIGINAL`, `ARUCO_MIP_36h12`, `APRILTAG_16h5`, `APRILTAG_25h9`, `APRILTAG_36h10`, `APRILTAG_36h11` |
| `marker_size` | `0.0742` | [m] side length of the black square |
| `image_compressed` | `false` | subscribe `image_raw/compressed` instead of `image_raw` |
| `image_is_rectified` | `false` | use the projection matrix `P` and no distortion |
| `publish_debug_image` | `false` | publish `marker/image` |
| `open_debug_image` | `false` | show the debug image (same drawing as `marker/image`) in an OpenCV window named after the node, e.g. `/p1a/aruco_detector`; needs a display |
| `distance_min` | `0.0` | [m] `MarkerDetection.distance_min` |
| `distance_max` | `0.0` | [m] `MarkerDetection.distance_max`, 0 for unknown |
| `distance_max_id` | `0.0` | [m] `MarkerDetection.distance_max_id`, 0 for unknown |
| `whitelist` | not set | ids of the markers to publish, e.g. `[1, 2, 5]`. Other markers are ignored and drawn gray and without pose in the debug image. Not set: all markers (ROS 2 does not accept an empty list `[]` in a parameter file) |

The launch file remaps the topics with the arguments `image` (default `camera/image_raw`), `camera_info`
(default `camera/camera_info`) and `detection_topic` (default `marker/detection`). The node is also a composable
node: `marker_aruco_opencv::ArucoDetectorNode`.

## License

BSD-3-Clause, see [LICENSE](LICENSE).
