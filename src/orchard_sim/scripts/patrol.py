#!/usr/bin/env python3
"""Visit orchard waypoints in a selected order using Nav2."""

from datetime import datetime, timezone
from itertools import chain, combinations, pairwise, permutations
import json
from math import cos, hypot, inf, isfinite, sin
from pathlib import Path
from time import monotonic, sleep

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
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
        raise ValueError("route_strategy must be 'fixed', 'row', or 'optimized'")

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


def route_length(route, distances):
    """Sum directed costs from the start through the final waypoint."""
    return sum(distances.get(leg, inf) for leg in pairwise((None, *route)))


def nearest_neighbor(baseline, distances):
    """Choose the shortest reachable next leg, breaking ties by row order."""
    remaining = list(baseline)
    route = []
    current = None
    while remaining:
        next_point = min(remaining, key=lambda point: distances.get((current, point), inf))
        if not isfinite(distances.get((current, next_point), inf)):
            return None
        route.append(next_point)
        remaining.remove(next_point)
        current = next_point
    return route


class NoCompleteRoute(RuntimeError):
    """The route strategies could not connect every requested waypoint."""


class WaypointFailed(RuntimeError):
    """Nav2 stopped or aborted an accepted motion goal."""


def optimize_route(baseline, distances):
    """Improve an open route by reversing waypoint segments."""
    nearest = nearest_neighbor(baseline, distances)
    best = baseline
    length = route_length(baseline, distances)
    if nearest is not None and route_length(nearest, distances) < length:
        best = nearest
        length = route_length(best, distances)
    if not isfinite(length):
        raise NoCompleteRoute('No complete route found by nearest neighbor or row order')

    while True:
        improved = best
        improved_length = length
        for first, last in combinations(range(len(best)), 2):
            candidate = best[:first] + best[first:last + 1][::-1] + best[last + 1:]
            candidate_length = route_length(candidate, distances)
            if candidate_length < improved_length - 1e-9:
                improved, improved_length = candidate, candidate_length
        if improved is best:
            return best, length
        best, length = improved, improved_length


def waypoint_pose(point):
    """Convert a map waypoint to a ROS pose."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(point['x'])
    pose.pose.position.y = float(point['y'])
    pose.pose.orientation.z = sin(point['yaw'] / 2)
    pose.pose.orientation.w = cos(point['yaw'] / 2)
    return pose


def path_length(path):
    """Sum the lengths between successive positions along a planar path."""
    positions = (pose.pose.position for pose in path.poses)
    return sum(
        hypot(end.x - start.x, end.y - start.y)
        for start, end in pairwise(positions)
    )


class PatrolOdometry:
    """Accumulate planar travel and elapsed simulation time from odometry."""

    def __init__(self):
        self.start = None
        self.last = None
        self.distance = 0.0
        self.samples = 0
        self.clock_reset = False

    def update(self, message):
        position = message.pose.pose.position
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        current = (stamp, position.x, position.y)
        if self.last is not None:
            prev_stamp, prev_x, prev_y = self.last
            if stamp == prev_stamp:
                return
            if stamp < prev_stamp:
                self.clock_reset = True
            else:
                self.distance += hypot(position.x - prev_x, position.y - prev_y)
        else:
            self.start = current
        self.last = current
        self.samples += 1

    def summary(self):
        valid = self.samples >= 2 and not self.clock_reset
        return {
            'start_odom_xy_m': list(self.start[1:]),
            'actual_distance_m': self.distance if valid else None,
            'execution_sim_s': (self.last[0] - self.start[0]) / 1e9 if valid else None,
            'odom_samples': self.samples,
            'odom_clock_reset': self.clock_reset,
        }


class Patrol(Node):
    """Execute a patrol route by sending one Nav2 goal at a time."""

    def __init__(self):
        super().__init__('orchard_patrol')
        default_file = Path(get_package_share_directory('orchard_sim')) / 'config/patrol_points.yaml'
        self.declare_parameter('waypoints_file', str(default_file))
        self.declare_parameter('goal_timeout_sec', 90.0)
        self.declare_parameter('route_strategy', 'fixed')
        self.declare_parameter('plan_only', False)
        self.declare_parameter('replan_on_failure', False)
        default_results = Path.home() / '.ros/orchard_patrol/results.jsonl'
        self.declare_parameter('results_file', str(default_results))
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
        goal.pose = waypoint_pose(point)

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
            rclpy.spin_until_future_complete(self, result, timeout_sec=5.0)
            if not result.done():
                raise RuntimeError('Timed-out goal did not reach a terminal state')
            if result.result().status == GoalStatus.STATUS_CANCELED:
                raise WaypointFailed(f'Goal timed out after {timeout:g} seconds')

        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            reason = (
                f'Nav2 status {response.status}, error {response.result.error_code}: '
                f'{response.result.error_msg}'
            )
            if response.status == GoalStatus.STATUS_ABORTED:
                raise WaypointFailed(reason)
            raise RuntimeError(reason)

    def measure_paths(self, points):
        """Query directed paths without sending any motion goals."""
        planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        try:
            if not planner.wait_for_server(timeout_sec=10.0):
                raise RuntimeError('Nav2 planning action is unavailable')

            indices = range(len(points))
            legs = chain(((None, end) for end in indices), permutations(indices, 2))
            distances = {}
            for start, end in legs:
                start_point = None if start is None else points[start]
                start_name = 'robot_start' if start_point is None else start_point['name']
                label = f"{start_name} -> {points[end]['name']}"
                distances[start, end] = self.measure_leg(planner, start_point, points[end], label)
            measured = sum(isfinite(length) for length in distances.values())
            self.get_logger().info(
                f'Path measurement complete: {measured} measured, '
                f'{len(distances) - measured} unreachable'
            )
            return distances
        finally:
            planner.destroy()

    def measure_leg(self, planner, start, end, label):
        goal = ComputePathToPose.Goal()
        goal.goal = waypoint_pose(end)
        if start is not None:
            goal.start = waypoint_pose(start)
            goal.use_start = True

        request = planner.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, request, timeout_sec=10.0)
        if not request.done() or not request.result().accepted:
            raise RuntimeError(f'{label}: Nav2 did not accept the path request')

        handle = request.result()
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=10.0)
        if not result.done():
            self.cancel_goal(handle)
            raise RuntimeError(f'{label}: path planning timed out')

        response = result.result()
        plan = response.result
        if response.status == GoalStatus.STATUS_SUCCEEDED and plan.path.poses:
            length = path_length(plan.path)
            self.get_logger().info(f'{label}: {length:.3f} m')
            return length

        if plan.error_code in (
            plan.START_OUTSIDE_MAP, plan.GOAL_OUTSIDE_MAP,
            plan.START_OCCUPIED, plan.GOAL_OCCUPIED, plan.NO_VALID_PATH,
        ):
            self.get_logger().warning(f'{label}: unreachable ({plan.error_msg})')
            return inf
        raise RuntimeError(f'{label}: planning error {plan.error_code}: {plan.error_msg}')

    def run(self):
        points = load_waypoints(self.get_parameter('waypoints_file').value)
        plan_only = self.get_parameter('plan_only').value
        strategy = self.get_parameter('route_strategy').value
        if plan_only and strategy != 'optimized':
            self.wait_for_nav2()
            self.measure_paths(points)
            return

        points = order_waypoints(points, 'row' if strategy == 'optimized' else strategy)
        timeout = self.get_parameter('goal_timeout_sec').value
        if not plan_only and (not isfinite(timeout) or timeout <= 0.0):
            raise ValueError('goal_timeout_sec must be positive and finite')
        self.get_logger().info('Waiting for Nav2 to become active')
        self.wait_for_nav2()

        planned_distance = None
        planning_wall_s = 0.0
        if strategy == 'optimized':
            planning_started = monotonic()
            distances = self.measure_paths(points)
            baseline = list(range(len(points)))
            baseline_length = route_length(baseline, distances)
            route, length = optimize_route(baseline, distances)
            baseline_label = f'{baseline_length:.3f} m' if isfinite(baseline_length) else 'unreachable'
            self.get_logger().info(f'Row baseline: {baseline_label}; optimized: {length:.3f} m')
            points = [points[index] for index in route]
            planned_distance = length
            planning_wall_s = monotonic() - planning_started

        names = ' -> '.join(point['name'] for point in points)
        self.get_logger().info(f'Route ({strategy}): {names}')
        if plan_only:
            return

        self.execute_route(points, timeout, {
            'strategy': strategy,
            'route': [point['name'] for point in points],
            'waypoints_file': self.get_parameter('waypoints_file').value,
            'planned_distance_m': planned_distance,
            'planning_wall_s': planning_wall_s,
            'replan_on_failure': self.get_parameter('replan_on_failure').value,
        })

    def execute_route(self, points, timeout, record):
        results_file = Path(self.get_parameter('results_file').value).expanduser()
        results_file.parent.mkdir(parents=True, exist_ok=True)
        odometry = PatrolOdometry()
        subscription = self.create_subscription(
            Odometry, '/odom', odometry.update, qos_profile_sensor_data,
        )
        try:
            with results_file.open('a', encoding='utf-8') as output:
                deadline = monotonic() + 5.0
                while odometry.start is None and monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.2)
                if odometry.start is None:
                    raise RuntimeError('No odometry received before starting the patrol')
                self.drive_and_record(points, timeout, record, odometry, output)
        finally:
            self.destroy_subscription(subscription)
        if record['status'] == 'partial':
            raise RuntimeError(
                f"Patrol partial: {record['completed_count']}/{len(points)} waypoints reached"
            )
        self.get_logger().info(f'Patrol complete: {len(points)} waypoints reached')

    def replan_remaining(self, pending):
        """Return a full reordered route or a single reachable next waypoint."""
        distances = self.measure_paths(pending)
        indices = list(range(len(pending)))
        try:
            order, _ = optimize_route(indices, distances)
        except NoCompleteRoute:
            first = min(indices, key=lambda index: distances[None, index])
            if not isfinite(distances[None, first]):
                return [], pending
            return [pending[first]], [point for index, point in enumerate(pending) if index != first]
        return [pending[index] for index in order], []

    def drive_and_record(self, points, timeout, record, odometry, output):
        record['started_at'] = datetime.now(timezone.utc).isoformat()
        start = monotonic()
        completed = []
        failed = []
        unavailable = []
        replans = []
        pending = list(points)
        deferred = []
        replan = False
        attempts = 0
        status = 'interrupted'
        active = None
        try:
            while pending or deferred:
                if replan or not pending:
                    remaining = pending + deferred
                    self.get_logger().info('Replanning unfinished waypoints from current robot pose')
                    pending, deferred = self.replan_remaining(remaining)
                    names = [point['name'] for point in pending]
                    replans.append(names)
                    if not pending:
                        unavailable = [point['name'] for point in deferred]
                        self.get_logger().warning(f'No reachable remaining waypoint: {unavailable}')
                        break
                    self.get_logger().info('Updated route: ' + ' -> '.join(names))
                    replan = False

                point = pending.pop(0)
                attempts += 1
                active = point['name']
                label = f"[{attempts}/{len(points)}] {active} ({point['row']})"
                self.get_logger().info(f"{label}: going to ({point['x']}, {point['y']})")
                try:
                    self.visit(point, timeout)
                except WaypointFailed as error:
                    if not record['replan_on_failure']:
                        raise RuntimeError(f'{label}: {error}') from error
                    failed.append({'waypoint': active, 'reason': str(error)})
                    self.get_logger().warning(f'{label}: skipped for this run ({error})')
                    active = None
                    replan = True
                    continue
                except RuntimeError as error:
                    raise RuntimeError(f'{label}: {error}') from error
                completed.append(active)
                self.get_logger().info(f'{label}: SUCCEEDED')
                active = None
            status = 'partial' if failed or unavailable else 'succeeded'
        except Exception as error:
            status = 'failed'
            record['error'] = str(error)
            raise
        finally:
            record.update(
                odometry.summary(),
                status=status,
                completed_waypoints=completed,
                completed_count=len(completed),
                failed_waypoints=failed,
                unreachable_waypoints=unavailable,
                replanned_routes=replans,
                total_waypoints=len(points),
                unfinished_waypoint=active,
                execution_wall_s=monotonic() - start,
            )
            output.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + '\n')
            self.get_logger().info(f'Patrol metrics saved to {output.name}')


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
