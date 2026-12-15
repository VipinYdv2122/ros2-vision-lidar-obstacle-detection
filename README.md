# ROS 2 Vision-LiDAR Obstacle Detection Pipeline (`ros2_vision_lidar_perception`)

A modular ROS 2 perception pipeline in **C++17 (`rclcpp`)** and **Python (`rclpy`)** that fuses RGB camera (`/camera/image_raw`) and 2D LiDAR (`/scan`) streams using OpenCV 4 to detect obstacles, estimate their distance and bearing, publish custom ROS 2 messages/actions, and benchmark end-to-end latency with `rosbag2`.

## Packages

### 1. `perception_interfaces`
- `msg/Obstacle.msg`: `id`, `label`, `distance_m`, `bearing_rad`, `bbox_x`, `bbox_y`, `bbox_w`, `bbox_h`, `confidence`
- `msg/ObstacleArray.msg`: `std_msgs/Header header`, `Obstacle[] obstacles`
- `action/ScanSector.action`:
  - **Goal**: `min_angle`, `max_angle`, `duration_sec`
  - **Feedback**: `obstacles_found`
  - **Result**: `ObstacleArray summary`

### 2. `perception_pipeline`
- `obstacle_detector_node` (C++17): Subscribes to `/camera/image_raw` and `/scan`, runs OpenCV HSV color + Canny edge contour extraction, projects bounding-box centroids to camera bearing, samples matching LiDAR sector rays for distance estimation, and publishes `/perception/obstacles`, `/perception/debug_image`, and `/perception/markers`.
- `scan_sector_action_server.py` (Python): `rclpy` Action Server implementing `scan_sector` (`ScanSector.action`) to aggregate obstacles in a bearing sector over a requested window.
- `benchmark_logger.py` (Python): Computes rolling FPS and end-to-end latency (`avg`, `min`, `p95`, `max` ms) from `/perception/obstacles` timestamps, with optional CSV export.

## Build (Ubuntu 22.04 Humble or Ubuntu 24.04 Jazzy)

```bash
colcon build --symlink-install
source install/setup.bash
```

## Usage

### 1. Live Perception Pipeline (e.g. alongside `diff_drive_autonomy`)
```bash
ros2 launch perception_pipeline perception.launch.py
```

### 2. Send a `ScanSector` Action Goal
```bash
ros2 action send_goal /scan_sector perception_interfaces/action/ScanSector \
  "{min_angle: -0.5, max_angle: 0.5, duration_sec: 3.0}" --feedback
```

### 3. Record & Replay Benchmark with `rosbag2`
Record a sample bag:
```bash
./src/perception_pipeline/bags/record_sample_bag.sh src/perception_pipeline/bags/sample_run
```

Replay deterministically with `--clock` and measure latency/FPS:
```bash
ros2 launch perception_pipeline replay_benchmark.launch.py \
  bag_path:=src/perception_pipeline/bags/sample_run \
  csv_output_path:=/tmp/perception_benchmark.csv
```
