Gate Cam Demo
================

This workspace contains a minimal ROS2 Python package `gate_cam_demo` demonstrating
camera-based gate centroid detection and a synthetic image publisher for testing.

Build and run
-------------

From the workspace root:

```bash
colcon build
source install/setup.bash

# launch camera node + mission-like nodes
ros2 launch gate_cam_demo gate_cam_debug.launch.py

# in another terminal publish synthetic images
python3 src/gate_cam_demo/gate_cam_demo/publish_test_gate_image.py --topic /color/image_raw --rate 5

# view outputs
ros2 topic echo /gate_mission/camera_center_error
ros2 topic echo /oakd/gate_detected
ros2 run image_tools show /gate_mission/debug_image
```

Tune parameters in the node via ROS params or modify HSV thresholds in the source.
# gate
