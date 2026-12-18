# marker_aruco_opencv

Detects ArUco (and AprilTag) markers in camera images with OpenCV and publishes them as
`marker_msgs/MarkerDetection`, e.g. as input for `marker_ekf2d` or for the RViz2 displays of
[marker_rviz_plugin](../marker_rviz_plugin). Only `marker_msgs` are published (and on request a debug image): no tf,
no `aruco_opencv_msgs`. It uses `cv::aruco::ArucoDetector` of the OpenCV `objdetect` module (OpenCV >= 4.7, no
opencv_contrib).

## Demo

Plays a bag of the real robot p1a (`/camera/image_raw`, `/camera/camera_info`, `/tf`, `/tf_static`), runs the
detector with the parameters of [`config/marker_aruco_opencv/default.yml`](config/marker_aruco_opencv/default.yml)
(debug image on) and RViz2 ([`config/rviz/demo.rviz`](config/rviz/demo.rviz)), on the bag time:

```bash
ros2 launch marker_aruco_opencv demo.launch.py
ros2 launch marker_aruco_opencv demo.launch.py rate:=0.5
ros2 launch marker_aruco_opencv demo.launch.py bag:=/path/to/other_bag
ros2 launch marker_aruco_opencv demo.launch.py params_file:=/path/to/aruco_detector.yml
```

![RViz2 with the detected markers in 3D, as overlay of the camera image and the debug image marker/image](res/screenshot_marker_aruco_opencv.png)

RViz2 shows the detections (`marker/detection`) in 3D and as overlay of the camera image, and the debug image
(`marker/image`). The bag `2026-12-11_16-12-37_camera_10s_zstd` (first 10 s, 119 MB, zstd compressed mcap) is not in git. If it
is missing, the launch file downloads `2026-12-11_16-12-37_camera_10s_zstd.tar` from the
[shared Google Drive folder](https://drive.google.com/drive/folders/1WO_m5T_iMdLxNYM4qXDlnpnwY6goz-9W)
(argument `bag_url`, `bag_url:=none` turns the download off) and extracts it into [`rosbag/`](rosbag). The install
folder links `share/marker_aruco_opencv/rosbag` to this folder, so the bag is downloaded once, not copied, and kept
after a rebuild.

## Node `aruco_detector`

```bash
ros2 run marker_aruco_opencv aruco_detector --ros-args -r image_raw:=camera/image_raw -r camera_info:=camera/camera_info
ros2 launch marker_aruco_opencv aruco_detector.launch.py
ros2 launch marker_aruco_opencv aruco_detector.launch.py namespace:=p1a image_compressed:=true use_sim_time:=true
ros2 launch marker_aruco_opencv aruco_detector.launch.py dictionary:=5X5_100 marker_size:=0.1
ros2 launch marker_aruco_opencv aruco_detector.launch.py publish_debug_image:=true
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
| `distance_min` | `0.0` | [m] `MarkerDetection.distance_min` |
| `distance_max` | `0.0` | [m] `MarkerDetection.distance_max`, 0 for unknown |
| `distance_max_id` | `0.0` | [m] `MarkerDetection.distance_max_id`, 0 for unknown |

The launch file remaps the topics with the arguments `image` (default `camera/image_raw`), `camera_info`
(default `camera/camera_info`) and `detection_topic` (default `marker/detection`). The node is also a composable
node: `marker_aruco_opencv::ArucoDetectorNode`.

## License

BSD-3-Clause, see [LICENSE](LICENSE).
