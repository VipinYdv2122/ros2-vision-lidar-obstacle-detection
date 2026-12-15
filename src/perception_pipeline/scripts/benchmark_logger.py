#!/usr/bin/env python3
"""Benchmark logger measuring end-to-end perception latency (ms) and FPS."""

import collections
import csv
import math
import time
from typing import Deque, Optional

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from perception_interfaces.msg import ObstacleArray


class BenchmarkLogger(Node):
    """Subscribes to ObstacleArray messages and reports latency and throughput."""

    def __init__(self) -> None:
        super().__init__('benchmark_logger')
        self.declare_parameter('obstacles_topic', '/perception/obstacles')
        self.declare_parameter('window_size', 100)
        self.declare_parameter('report_period_sec', 2.0)
        self.declare_parameter('csv_output_path', '')

        topic = self.get_parameter('obstacles_topic').get_parameter_value().string_value
        window_size = self.get_parameter('window_size').get_parameter_value().integer_value
        report_period = self.get_parameter('report_period_sec').get_parameter_value().double_value
        csv_path = self.get_parameter('csv_output_path').get_parameter_value().string_value

        self._latencies_ms: Deque[float] = collections.deque(maxlen=max(10, window_size))
        self._frame_times_ns: Deque[int] = collections.deque(maxlen=max(10, window_size))
        self._total_frames = 0
        self._total_obstacles = 0
        self._last_wall_time = time.monotonic()

        self._csv_file = None
        self._csv_writer: Optional[csv.writer] = None
        if csv_path:
            self._csv_file = open(csv_path, 'w', newline='', encoding='utf-8')
            self._csv_writer = csv.writer(self._csv_file)
            self._csv_writer.writerow(
                ['frame_idx', 'stamp_ns', 'latency_ms', 'obstacles_count']
            )

        self._sub = self.create_subscription(
            ObstacleArray,
            topic,
            self._callback,
            10,
        )
        self._timer = self.create_timer(report_period, self._report_stats)
        self.get_logger().info(f'BenchmarkLogger monitoring {topic}')

    def _callback(self, msg: ObstacleArray) -> None:
        now_ros = self.get_clock().now()
        msg_time = Time.from_msg(msg.header.stamp)
        latency_ms = (now_ros.nanoseconds - msg_time.nanoseconds) / 1e6

        # Ignore negative clock skew from initial bag startup
        if latency_ms >= 0.0:
            self._latencies_ms.append(latency_ms)

        self._frame_times_ns.append(now_ros.nanoseconds)
        self._total_frames += 1
        self._total_obstacles += len(msg.obstacles)

        if self._csv_writer is not None:
            self._csv_writer.writerow(
                [self._total_frames, msg_time.nanoseconds, f'{latency_ms:.3f}', len(msg.obstacles)]
            )

    def _report_stats(self) -> None:
        if self._total_frames == 0 or not self._latencies_ms:
            self.get_logger().info('Waiting for /perception/obstacles messages...')
            return

        sorted_lat = sorted(self._latencies_ms)
        n = len(sorted_lat)
        avg_lat = sum(sorted_lat) / n
        min_lat = sorted_lat[0]
        max_lat = sorted_lat[-1]
        p95_idx = min(n - 1, math.floor(0.95 * n))
        p95_lat = sorted_lat[p95_idx]

        fps = 0.0
        if len(self._frame_times_ns) >= 2:
            span_s = (self._frame_times_ns[-1] - self._frame_times_ns[0]) / 1e9
            if span_s > 0.0:
                fps = (len(self._frame_times_ns) - 1) / span_s

        self.get_logger().info(
            f'Frames={self._total_frames} | Obstacles={self._total_obstacles} | '
            f'FPS={fps:.2f} | Latency(ms): avg={avg_lat:.2f}, min={min_lat:.2f}, '
            f'p95={p95_lat:.2f}, max={max_lat:.2f}'
        )

    def destroy_node(self) -> bool:
        if self._csv_file is not None:
            self._csv_file.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BenchmarkLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
