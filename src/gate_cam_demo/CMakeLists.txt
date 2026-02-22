cmake_minimum_required(VERSION 3.5)
project(gate_cam_demo)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

install(
    PROGRAMS
    gate_cam_demo/camera_gate_node.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME camera_gate_node
)

install(
    PROGRAMS
    gate_cam_demo/camera_color_test_node.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME camera_color_test_node
)

install(
    PROGRAMS
    gate_cam_demo/publish_test_gate_image.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME publish_test_gate_image
)

install(
    PROGRAMS
    gate_cam_demo/pi_measure_sim.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME pi_measure_sim
)

install(
    PROGRAMS
    gate_cam_demo/pi_lidar_node.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME pi_lidar_node
)

install(
    DIRECTORY config
    DESTINATION share/${PROJECT_NAME}
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

ament_package()
