# tuw_marker

Metapackage of the [tuw_marker](..) repository and its demos, Python only (launch files, rviz configs, the config
files of the demos and a bag download).

## Demos

tuw_marker holds demos for the marker_* package collection using bag files. 
The bag files are not stored on GitHub and need to be downloaded because they are too big to host on GitHub, see [Bags](#bags).

```bash
colcon build --packages-up-to tuw_marker   # all packages of the repository
source install/setup.bash
ros2 launch tuw_marker server.launch.py
ros2 launch tuw_marker aruco_opencv.launch.py
ros2 launch tuw_marker ekf2d.launch.py
ros2 launch tuw_marker ekf2d_full_demo.launch.py
```

| Launch file | Shows | Bag |
|---|---|---|
| [`server.launch.py`](launch/server.launch.py) | the marker map of [marker_server](../marker_server) | none |
| [`aruco_opencv.launch.py`](launch/aruco_opencv.launch.py) | ArUco detection with [marker_aruco_opencv](../marker_aruco_opencv) | `2026-12-11_16-12-37_camera_10s_zstd` (119 MB) |
| [`ekf2d.launch.py`](launch/ekf2d.launch.py) | EKF self-localization with [marker_ekf2d](../marker_ekf2d) | `p1a_2026-12-11_16-12-37_jpeg90` (377 MB) |
| [`ekf2d_full_demo.launch.py`](launch/ekf2d_full_demo.launch.py) | ArUco detection, marker map and EKF self-localization together | `p1a_2026-12-11_16-12-37_zstd` (1.4 GB) |

## server.launch.py

Starts `marker_server` with [`config/marker_server/playground-180x300.yml`](config/marker_server/playground-180x300.yml)
and RViz2 ([`config/rviz/server.rviz`](config/rviz/server.rviz)) showing the markers on `/marker/map`:

```bash
ros2 launch tuw_marker server.launch.py
ros2 launch tuw_marker server.launch.py markers_file:=/path/to/markers.yml
```

![RViz2 showing the marker map of playground-180x300.yml](../marker_server/res/screenshot_rviz_marker_server.jpg)

## aruco_opencv.launch.py

[`launch/aruco_opencv.launch.py`](launch/aruco_opencv.launch.py) plays a bag of the real robot p1a
(`/camera/image_raw`, `/camera/camera_info`, `/tf`, `/tf_static`), runs the `aruco_detector` of [marker_aruco_opencv](../marker_aruco_opencv) with its
[`config/marker_aruco_opencv/playground-180x300.yml`](config/marker_aruco_opencv/playground-180x300.yml) (debug image
on) and RViz2 ([`config/rviz/aruco_opencv.rviz`](config/rviz/aruco_opencv.rviz)), on the bag time:

```bash
ros2 launch tuw_marker aruco_opencv.launch.py
ros2 launch tuw_marker aruco_opencv.launch.py rate:=0.5
ros2 launch tuw_marker aruco_opencv.launch.py bag:=/path/to/other_bag
ros2 launch tuw_marker aruco_opencv.launch.py params_file:=/path/to/aruco_detector.yml
```

![RViz2 with the detected markers in 3D, as overlay of the camera image and the debug image marker/image](../marker_aruco_opencv/res/screenshot_marker_aruco_opencv.png)

RViz2 shows the detections (`marker/detection`) in 3D and as overlay of the camera image, and the debug image
(`marker/image`). The bag `2026-12-11_16-12-37_camera_10s_zstd` (first 10 s, 119 MB, zstd compressed mcap) is
downloaded on the first start, see [Bags](#bags).

## ekf2d.launch.py

```bash
ros2 launch tuw_marker ekf2d.launch.py
ros2 launch tuw_marker ekf2d.launch.py rate:=0.5
```

![ekf2D demo in rviz](../marker_ekf2d/res/screenshot_ekf2d_playground00.png)

The demo in rviz: the known markers `#0` to `#7` of the playground, the robot at its estimated pose
(`Robot on Map (Selfloc)`), the marker detections and the camera image of the bag.

[`launch/ekf2d.launch.py`](launch/ekf2d.launch.py) plays the bag `p1a_2026-12-11_16-12-37_jpeg90`
(the real robot p1a, 100 s), includes `ekf_and_map.launch.py` of [marker_ekf2d](../marker_ekf2d) (`ekf2D` with the
parameters of [`config/marker_ekf2d/playground-180x300.yml`](config/marker_ekf2d/playground-180x300.yml), `marker_server` with
[`config/marker_server/playground-180x300.yml`](config/marker_server/playground-180x300.yml))
and starts rviz with [`config/rviz/ekf2d.rviz`](config/rviz/ekf2d.rviz).

- Everything runs in the namespace `p1a`, with `/tf` and `/tf_static` remapped to the relative `p1a/tf` and
  `p1a/tf_static`, as in the bag.
- All nodes use the bag time (`use_sim_time`). The bag has no `/clock`, so the player publishes it (`--clock`).
- The bag already holds the marker detections. They were recorded on `p1a/marker`; the player remaps them to
  `p1a/marker/detection`. No aruco tracker is needed. The camera image
  is jpeg compressed (`p1a/camera/image_raw/compressed`); the rviz camera display uses the `compressed`
  transport.
- The player starts after `delay` (2 s), so `ekf2D` and rviz don't miss `tf_static` and the first markers.
- The bag (377 MB) is downloaded on the first start, see [Bags](#bags).

| Argument | Default | Description |
|---|---|---|
| `namespace` | `p1a` | namespace of `ekf2D`, rviz and the bag topics (other values remap the bag topics) |
| `bag` | `rosbag/p1a_2026-12-11_16-12-37_jpeg90` | bag to play |
| `bag_url` | the shared Google Drive folder | folder with `<bag name>.tar`, downloaded if the bag is missing; `none` = no download |
| `rate` | `1.0` | playback speed |
| `delay` | `2.0` | [s] wait before the bag is played |
| `params_file` | `config/marker_ekf2d/playground-180x300.yml` | parameter file of `ekf2D` |
| `markers_file` | `config/marker_server/playground-180x300.yml` | markers file published by `marker_server` on `marker/map` |
| `rviz` | `true` | start rviz |
| `rviz_config` | `config/rviz/ekf2d.rviz` | rviz config file |
| `initial_x`, `initial_y`, `initial_yaw` | empty | initial pose of the filter; overrides `params_file` if set |

## ekf2d_full_demo.launch.py

```bash
ros2 launch tuw_marker ekf2d_full_demo.launch.py
ros2 launch tuw_marker ekf2d_full_demo.launch.py rate:=0.5
```

![Full ekf2D demo in rviz: marker map, robot pose, detections and the debug image of the aruco_detector](../marker_ekf2d/res/screenshot_ekf2d_full_demo.png)

The full pipeline on the raw camera image: [`launch/ekf2d_full_demo.launch.py`](launch/ekf2d_full_demo.launch.py)
plays the bag `p1a_2026-12-11_16-12-37_zstd` (the real robot p1a, 100 s, raw camera image) and starts, all in the
namespace `p1a` and on the bag time:

- the `aruco_detector` of [marker_aruco_opencv](../marker_aruco_opencv) with its
  [`config/marker_aruco_opencv/playground-180x300.yml`](config/marker_aruco_opencv/playground-180x300.yml), which
  detects the markers in `p1a/camera/image_raw` and publishes them on `p1a/marker/detection` and the debug image on
  `p1a/marker/image`,
- `marker_server` and `ekf2D`, included with `ekf_and_map.launch.py` of [marker_ekf2d](../marker_ekf2d), as in
  [ekf2d.launch.py](#ekf2dlaunchpy),
- rviz with [`config/rviz/ekf2d_full.rviz`](config/rviz/ekf2d_full.rviz) (as `ekf2d.rviz`, the camera display
  shows the debug image `marker/image`).

The player plays only `/clock`, `/p1a/camera/camera_info`, `/p1a/camera/image_raw`, `/p1a/robot_description`,
`/p1a/tf` and `/p1a/tf_static` (`ros2 bag play --topics`). The detections recorded in the bag (`/p1a/marker`,
`/p1a/aruco_detections`) are not played, they come from the `aruco_detector`. The bag has no `/clock`, so the
player publishes it (`--clock`). The bag (1.4 GB) is downloaded on the first start, see [Bags](#bags).

| Argument | Default | Description |
|---|---|---|
| `namespace` | `p1a` | namespace of the nodes, rviz and the bag topics (other values remap the bag topics) |
| `bag` | `rosbag/p1a_2026-12-11_16-12-37_zstd` | bag to play |
| `bag_url` | the shared Google Drive folder | folder with `<bag name>.tar`, downloaded if the bag is missing; `none` = no download |
| `rate` | `1.0` | playback speed |
| `delay` | `2.0` | [s] wait before the bag is played |
| `aruco_params_file` | `config/marker_aruco_opencv/playground-180x300.yml` | parameter file of the `aruco_detector` |
| `ekf_params_file` | `config/marker_ekf2d/playground-180x300.yml` | parameter file of `ekf2D` |
| `markers_file` | `config/marker_server/playground-180x300.yml` | markers file published by `marker_server` on `marker/map` |
| `rviz` | `true` | start rviz |
| `rviz_config` | `config/rviz/ekf2d_full.rviz` | rviz config file |

## Config files

The demos use copies of the config files of the marker_* packages, in [`config/`](config) of this package, one
folder per package, named after the playground they are set up for (`playground-180x300.yml`). Change them here to
try other parameters in the demos; the packages keep their own defaults.

| File | Copy of | Used by |
|---|---|---|
| [`config/marker_server/playground-180x300.yml`](config/marker_server/playground-180x300.yml) | [marker_server](../marker_server/config/marker_server/playground-180x300.yml), [marker_ekf2d](../marker_ekf2d/config/marker_server/playground-180x300.yml) | `server`, `ekf2d`, `ekf2d_full_demo` |
| [`config/marker_aruco_opencv/playground-180x300.yml`](config/marker_aruco_opencv/playground-180x300.yml) | [marker_aruco_opencv](../marker_aruco_opencv/config/marker_aruco_opencv/default.yml) | `aruco_opencv`, `ekf2d_full_demo` |
| [`config/marker_ekf2d/playground-180x300.yml`](config/marker_ekf2d/playground-180x300.yml) | [marker_ekf2d](../marker_ekf2d/config/marker_ekf2d/ekf2d.yml) | `ekf2d`, `ekf2d_full_demo` |
| [`config/rviz/`](config/rviz) | (only here) | rviz of all demos |

## Bags

The bags are not in git. They are in a
[shared Google Drive folder](https://drive.google.com/drive/folders/1WO_m5T_iMdLxNYM4qXDlnpnwY6goz-9W), each as
`<bag name>.tar` (a tar of the bag folder). If the bag of a demo is missing, the launch file downloads and extracts
it into [`rosbag/`](rosbag) of this **source** package, so it is downloaded once and kept after a rebuild. Only
`rosbag/.gitkeep` is in git, `.gitignore` ignores the bags.

This needs `colcon build --symlink-install`: then the installed Python package links to the source, and
`default_bag_dir()` finds the source package. Without it, the bags go to `~/.ros/tuw_marker/rosbag`
(`$ROS_HOME/tuw_marker/rosbag`), never into the install folder.

- [`tuw_marker/rosbag_download.py`](tuw_marker/rosbag_download.py) does the download with the Python standard
  library only (no `gdown`): the file list comes from the embedded folder view of the shared folder, the file is
  downloaded with `confirm=t`, which skips the virus scan page of large files.
- Launch arguments of the bag demos: `bag` (bag folder, default in `rosbag/`) and `bag_url`
  (shared folder, `bag_url:=none` turns the download off).
- Download without a demo, or list the bags of the folder:

```bash
ros2 run tuw_marker download_bag p1a_2026-12-11_16-12-37_jpeg90
ros2 run tuw_marker download_bag --list
```

## License

BSD-3-Clause, see [LICENSE](LICENSE).
