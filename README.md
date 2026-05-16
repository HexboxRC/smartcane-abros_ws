 # SmartCane / NavCane ROS 2 Workspace

This repository contains the ROS 2 Jazzy workspace for the SmartCane/NavCane project.

SmartCane is an autonomous assistive navigation platform that uses LiDAR, camera perception, sensor fusion, localization, navigation, safety monitoring, and voice interaction to support indoor mobility.

## System

- Raspberry Pi
- Ubuntu 24.04
- ROS 2 Jazzy
- RPLIDAR A1
- USB camera
- IMU
- Ultrasonic sensor
- Wheel encoders
- Motor controller
- Mecanum wheel base
- SLAM Toolbox
- Nav2

## Main ROS Packages

```text
src/
├── ab_apps/
├── ab_bringup/
├── ab_camera/
├── ab_control/
├── ab_fusion/
├── ab_lidar/
│   └── sllidar_ros2/
├── ab_object_detection/
├── ab_sensors/
└── ab_voice/
