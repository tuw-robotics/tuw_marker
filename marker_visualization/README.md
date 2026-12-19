# marker_visualization

Shows the result of a self-localization, e.g. the pose of [marker_ekf2d](../marker_ekf2d), in a MathGL (FLTK)
window: the last pose received on `pose` (`geometry_msgs/PoseWithCovarianceStamped`) as an arrow with its x, y
uncertainty as 2 sigma ellipse, on a grid of -2 m to 2 m.

```bash
sudo apt install libmgl-dev   # MathGL has no rosdep key
colcon build --packages-select marker_visualization
ros2 run marker_visualization viz --ros-args -r pose:=/p1a/pose
```

The window runs in its own thread, all FLTK calls stay there. The node is also a component
(`marker_visualization::VizNode`).

## License

BSD-3-Clause, see [LICENSE](LICENSE).
