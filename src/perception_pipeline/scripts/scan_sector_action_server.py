#!/usr/bin/env python3
"""ROS 2 Action Server implementing perception_interfaces/action/ScanSector."""

import threading
import time
from typing import Dict

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from perception_interfaces.action import ScanSector
from perception_interfaces.msg import Obstacle, ObstacleArray


class ScanSectorActionServer(Node):
    """Collects obstacles inside a requested bearing sector over a duration."""

    def __init__(self) -> None:
        super().__init__('scan_sector_action_server')
        self.declare_parameter('obstacles_topic', '/perception/obstacles')
        obstacles_topic = self.get_parameter('obstacles_topic').get_parameter_value().string_value

        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._latest_obstacles: ObstacleArray | None = None

        self._sub = self.create_subscription(
            ObstacleArray,
            obstacles_topic,
            self._obstacles_callback,
            10,
            callback_group=self._cb_group,
        )

        self._action_server = ActionServer(
            self,
            ScanSector,
            'scan_sector',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )
        self.get_logger().info(
            f'ScanSector action server ready (listening on {obstacles_topic})'
        )

    def _obstacles_callback(self, msg: ObstacleArray) -> None:
        with self._lock:
            self._latest_obstacles = msg

    def _goal_callback(self, goal_request: ScanSector.Goal) -> GoalResponse:
        if goal_request.min_angle > goal_request.max_angle:
            self.get_logger().warn(
                f'Rejecting goal: min_angle ({goal_request.min_angle:.3f}) > '
                f'max_angle ({goal_request.max_angle:.3f})'
            )
            return GoalResponse.REJECT
        if goal_request.duration_sec <= 0.0:
            self.get_logger().warn(
                f'Rejecting goal: duration_sec ({goal_request.duration_sec:.2f}) must be > 0'
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        self.get_logger().info('Received cancel request for ScanSector goal')
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle) -> ScanSector.Result:
        goal = goal_handle.request
        self.get_logger().info(
            f'Executing ScanSector: angle=[{goal.min_angle:.2f}, {goal.max_angle:.2f}] rad, '
            f'duration={goal.duration_sec:.2f}s'
        )

        feedback_msg = ScanSector.Feedback()
        aggregated: Dict[str, Obstacle] = {}
        latest_header = None

        start_wall = time.monotonic()
        poll_period = 0.1

        while (time.monotonic() - start_wall) < goal.duration_sec:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result = ScanSector.Result()
                result.summary = self._build_summary(latest_header, aggregated)
                return result

            with self._lock:
                snapshot = self._latest_obstacles

            if snapshot is not None:
                latest_header = snapshot.header
                for obs in snapshot.obstacles:
                    if goal.min_angle <= obs.bearing_rad <= goal.max_angle:
                        # Deduplicate by label + coarse bearing bucket during the scan window
                        bucket = round(obs.bearing_rad, 1)
                        key = f'{obs.label}_{bucket}'
                        prev = aggregated.get(key)
                        if prev is None or obs.confidence > prev.confidence:
                            aggregated[key] = obs

            feedback_msg.obstacles_found = len(aggregated)
            goal_handle.publish_feedback(feedback_msg)
            time.sleep(poll_period)

        goal_handle.succeed()
        result = ScanSector.Result()
        result.summary = self._build_summary(latest_header, aggregated)
        self.get_logger().info(
            f'ScanSector completed with {len(result.summary.obstacles)} obstacles in sector'
        )
        return result

    def _build_summary(self, header, aggregated: Dict[str, Obstacle]) -> ObstacleArray:
        summary = ObstacleArray()
        if header is not None:
            summary.header = header
        else:
            summary.header.stamp = self.get_clock().now().to_msg()
            summary.header.frame_id = 'camera_link'
        summary.obstacles = list(aggregated.values())
        return summary


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanSectorActionServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
