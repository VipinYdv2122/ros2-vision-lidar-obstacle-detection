# Rosbag2 Datasets

Place recorded `rosbag2` directories here (for example `sample_run/`) for deterministic offline replay and benchmarking.

## Record from Simulation (Project 1)

With `diff_drive_autonomy` running, record the sensor streams:

```bash
./record_sample_bag.sh ./sample_run
```

## Replay & Benchmark

```bash
ros2 launch perception_pipeline replay_benchmark.launch.py bag_path:=$(pwd)/sample_run
```
