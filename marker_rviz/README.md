# marker_rviz
RViz2 (ROS 2 lyrical) plugins to visualize marker_msgs: MarkerDetection, MarkerWithCovarianceStamped and MarkerWithCovarianceArray.

![RViz2 demo](res/screenshot_rviz.jpg)

## Demo

`scripts/send_demo_msgs.py` publishes demo messages on `marker_detection` (`MarkerDetection`, frame `base_link`),
`marker_with_cov` (`MarkerWithCovarianceStamped`, frame `base_link`) and `marker_cov_array` (`MarkerWithCovarianceArray`, frame `map`)
and the tf `map -> base_link`. The launch file starts it together with rviz2 and `config/rviz/demo.rviz`.

```bash
ros2 launch marker_rviz demo.launch.py
ros2 launch marker_rviz demo.launch.py rviz:=false   # only the demo node
```

Or start both parts by hand:

```bash
ros2 run marker_rviz send_demo_msgs.py
rviz2 -d $(ros2 pkg prefix marker_rviz)/share/marker_rviz/config/rviz/demo.rviz
```
