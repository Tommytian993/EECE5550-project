#!/usr/bin/env python3
"""Visit orchard waypoints in a selected order using Nav2."""

from math import cos, isfinite, sin
from pathlib import Path
from time import monotonic, sleep

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
import yaml


def load_waypoints(path):
    """Validate the entire route before sending any motion goals."""
    document = yaml.safe_load(Path(path).read_text())
    points = document.get('waypoints') if isinstance(document, dict) else None
    if not isinstance(points, list) or not points:
        raise ValueError('Expected a non-empty waypoints list')

    for index, point in enumerate(points, start=1):
        if not isinstance(point, dict):
            raise ValueError(f'Waypoint {index} must be a mapping')
        for field in ('name', 'row'):
            value = point.get(field)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f'Waypoint {index}: {field} must be a non-empty string')
        for field in ('x', 'y', 'yaw'):
            value = point.get(field)
            if type(value) not in (int, float) or not isfinite(value):
                raise ValueError(f'Waypoint {index}: {field} must be a finite number')
    return points


def order_waypoints(points, strategy):
    """Order orchard points by file order or by alternating row direction."""
    if strategy == 'fixed':
        return points
    if strategy != 'row':
        raise ValueError("route_strategy must be 'fixed' or 'row'")

    rows = {}
    for point in points:
        rows.setdefault(point['row'], []).append(point)

    ordered = []
    reverse = False
    for row_points in rows.values():
        ordered.extend(sorted(row_points, key=lambda point: point['x'], reverse=reverse))
        if len(row_points) > 1:
            reverse = not reverse
    return ordered


class Patrol(Node):
    """Submit the next goal only after the current one succeeds."""

    def __init__(self):
        super().__init__('orchard_patrol')
        default_file = Path(get_package_share_directory('orchard_sim')) / 'config/patrol_points.yaml'
        self.declare_parameter('waypoints_file', str(default_file))
        self.declare_parameter('goal_timeout_sec', 90.0)
        self.declare_parameter('route_strategy', 'fixed')
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.navigator_state = self.create_client(GetState, '/bt_navigator/get_state')

    def wait_for_nav2(self):
        deadline = monotonic() + 45.0
        while monotonic() < deadline:
            if self.navigator_state.wait_for_service(timeout_sec=1.0):
                reply = self.navigator_state.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, reply, timeout_sec=1.0)
                if not reply.done():
                    self.navigator_state.remove_pending_request(reply)
                elif reply.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    if self.navigator.wait_for_server(timeout_sec=1.0):
                        return
                sleep(0.25)
        raise RuntimeError('Nav2 did not become active within 45 seconds')

    def cancel_goal(self, handle):
        reply = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, reply, timeout_sec=5.0)
        if not reply.done() or not reply.result().goals_canceling:
            self.get_logger().warning('Nav2 did not confirm goal cancellation')

    def visit(self, point, timeout):
        goal = NavigateToPose.Goal()
        # 时间戳保持为零，Nav2 使用最新的 TF。仅需将二维朝向转换成四元数。
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(point['x'])
        goal.pose.pose.position.y = float(point['y'])
        goal.pose.pose.orientation.z = sin(point['yaw'] / 2)
        goal.pose.pose.orientation.w = cos(point['yaw'] / 2)

        request = self.navigator.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, request)
        handle = request.result()
        if not handle.accepted:
            raise RuntimeError('Nav2 rejected the goal')

        result = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
        except KeyboardInterrupt:
            self.cancel_goal(handle)
            raise
        if not result.done():
            self.cancel_goal(handle)
            raise RuntimeError(f'Goal timed out after {timeout:g} seconds')

        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f'Nav2 status {response.status}, error {response.result.error_code}: '
                f'{response.result.error_msg}'
            )

    def run(self):
        points = load_waypoints(self.get_parameter('waypoints_file').value)
        strategy = self.get_parameter('route_strategy').value
        points = order_waypoints(points, strategy)
        timeout = self.get_parameter('goal_timeout_sec').value
        if not isfinite(timeout) or timeout <= 0.0:
            raise ValueError('goal_timeout_sec must be positive and finite')
        names = ' -> '.join(point['name'] for point in points)
        self.get_logger().info(f"Route ({strategy}): {names}")
        self.get_logger().info('Waiting for Nav2 to become active')
        self.wait_for_nav2()

        for index, point in enumerate(points, start=1):
            label = f"[{index}/{len(points)}] {point['name']} ({point['row']})"
            self.get_logger().info(f"{label}: going to ({point['x']}, {point['y']})")
            try:
                self.visit(point, timeout)
            except RuntimeError as error:
                raise RuntimeError(f'{label}: {error}') from error
            self.get_logger().info(f'{label}: SUCCEEDED')
        self.get_logger().info(f'Patrol complete: {len(points)} waypoints reached')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Patrol()
    try:
        node.run()
        return 0
    except (OSError, ValueError, yaml.YAMLError, RuntimeError) as error:
        node.get_logger().error(str(error))
        return 1
    except KeyboardInterrupt:
        node.get_logger().info('Patrol interrupted')
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
