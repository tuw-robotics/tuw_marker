# marker_rviz
RViz2 (ROS 2 lyrical) plugins to visualize marker_msgs: MarkerDetection, MarkerWithCovarianceStamped and MarkerWithCovarianceArray.

![RViz2 demo](res/screenshot_rviz.jpg)

```bash
ros2 run marker_rviz send_demo_msgs.py
rviz2 -d $(ros2 pkg prefix marker_rviz)/share/marker_rviz/config/rviz/demo.rviz
```
