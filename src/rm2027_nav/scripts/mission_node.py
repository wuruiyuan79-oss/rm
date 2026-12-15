#!/usr/bin/env python3
"""Programmatic initial-pose, single-goal and waypoint mission for the RM2027 nav task."""

from __future__ import annotations

import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


# Red-team start point: RMUL2027_3v3_map, facing the central capture zone.
START_X = 1.20
START_Y = 7.00
START_YAW = -0.4978

# Single-point navigation target.
SINGLE_GOAL = (6.20, 5.80, 0.0)

# Waypoint navigation: all points are in open cells of RMUL2027_3v3_map.
WAYPOINTS = [
    (6.80, 6.60, 0.0),
    (5.20, 6.40, 0.0),
    (5.00, 5.20, 0.0),
]


def make_pose(navigator: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    """Create a map-frame pose stamped with the node's (possibly simulated) clock."""
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def wait_for_task(navigator: BasicNavigator, label: str) -> TaskResult:
    """Wait for the current action, logging progress without flooding the terminal."""
    last_log_ns = navigator.get_clock().now().nanoseconds
    while not navigator.isTaskComplete() and rclpy.ok():
        now_ns = navigator.get_clock().now().nanoseconds
        if now_ns - last_log_ns >= 2_000_000_000:
            feedback = navigator.getFeedback()
            if feedback is not None:
                parts = [f"{label} running"]
                remaining = getattr(feedback, "distance_remaining", None)
                if remaining is not None:
                    parts.append(f"distance_remaining={remaining:.2f}m")
                current = getattr(feedback, "current_waypoint", None)
                if current is not None:
                    parts.append(f"current_waypoint={current}")
                navigator.get_logger().info(" | ".join(parts))
            last_log_ns = now_ns
    result = navigator.getResult()
    navigator.get_logger().info(f"{label} result: {result.name}")
    return result


def main() -> int:
    rclpy.init()
    navigator = BasicNavigator()
    success = False
    try:
        navigator.get_logger().info(
            f"RM2027 navigation mission: publishing initial pose "
            f"({START_X:.2f}, {START_Y:.2f}, yaw={START_YAW:.4f})"
        )
        initial_pose = make_pose(navigator, START_X, START_Y, START_YAW)
        navigator.setInitialPose(initial_pose)

        # Also waits until AMCL has consumed the initial pose and bt_navigator is active.
        navigator.get_logger().info("Waiting for Nav2 localizer and navigation stack ...")
        navigator.waitUntilNav2Active(localizer="amcl")
        navigator.get_logger().info("Nav2 is active; starting programmatic navigation")

        single_pose = make_pose(navigator, *SINGLE_GOAL)
        navigator.get_logger().info(
            f"Single goal -> ({SINGLE_GOAL[0]:.2f}, {SINGLE_GOAL[1]:.2f})"
        )
        if not navigator.goToPose(single_pose):
            navigator.get_logger().error("Single-goal request was rejected")
            return 1
        single_result = wait_for_task(navigator, "single goal")
        if single_result != TaskResult.SUCCEEDED:
            navigator.get_logger().error("Single-goal navigation failed; stopping mission")
            return 1

        waypoint_poses = [make_pose(navigator, *point) for point in WAYPOINTS]
        navigator.get_logger().info(
            "Waypoint navigation -> " + ", ".join(
                f"({x:.2f}, {y:.2f})" for x, y, _ in WAYPOINTS
            )
        )
        if not navigator.followWaypoints(waypoint_poses):
            navigator.get_logger().error("Waypoint request was rejected")
            return 1
        waypoint_result = wait_for_task(navigator, "waypoints")
        success = waypoint_result == TaskResult.SUCCEEDED

        if success:
            navigator.get_logger().info("MISSION_COMPLETE: initial pose + single goal + waypoints")
        else:
            navigator.get_logger().error("MISSION_FAILED: waypoint navigation did not succeed")
        return 0 if success else 1
    finally:
        navigator.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
