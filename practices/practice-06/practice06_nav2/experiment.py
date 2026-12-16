"""Run separate Webots sessions and score the NavigateThroughPoses action from GT."""

import argparse
from collections import deque
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml

PACKAGE = 'practice06_nav2'
NANOSEC = 1_000_000_000
MAX_SAMPLE_GAP = 65_000_000
STARTUP_TIMEOUT = 60.0


def stamp_ns(stamp):
    return stamp.sec * NANOSEC + stamp.nanosec


def planar_pose(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return pose.position.x, pose.position.y, yaw


class Experiment(Node):
    def __init__(self):
        super().__init__('practice06_experiment', parameter_overrides=[
            Parameter('use_sim_time', value=True),
        ])
        self.gt = {}
        self.contacts = {}
        self.goal_handle = None
        self.amcl_samples = deque(maxlen=4096)
        self.create_subscription(PoseStamped, '/ground_truth/pose', self.on_gt, 50)
        self.create_subscription(PoseArray, '/ground_truth/contacts', self.on_contacts, 50)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        self.action = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.navigator = self.create_client(GetState, '/bt_navigator/get_state')

    def on_gt(self, message):
        self.gt[stamp_ns(message.header.stamp)] = planar_pose(message.pose)

    def on_contacts(self, message):
        self.contacts[stamp_ns(message.header.stamp)] = [
            (point.position.x, point.position.y, point.position.z)
            for point in message.poses
        ]

    def on_amcl(self, message):
        self.amcl_samples.append((stamp_ns(message.header.stamp), *planar_pose(message.pose.pose)))

    def wait(self, predicate, process, deadline, failure, end_ns=None):
        while not predicate():
            if process.poll() is not None:
                raise RuntimeError(f'Launch exited with status {process.returncode}')
            if end_ns is not None and self.get_clock().now().nanoseconds >= end_ns:
                raise TimeoutError('Simulation time limit reached')
            if time.monotonic() >= deadline:
                raise TimeoutError(failure)
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self, route, process, report):
        startup = time.monotonic() + STARTUP_TIMEOUT
        self.wait(
            lambda: self.action.server_is_ready() and self.navigator.service_is_ready()
            and self.gt and self.contacts and self.amcl_samples,
            process, startup, 'Nav2, AMCL or Webots data not ready',
        )
        while True:
            state = self.navigator.call_async(GetState.Request())
            self.wait(state.done, process, startup, 'Navigator lifecycle request timed out')
            if state.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                break
            rclpy.spin_once(self, timeout_sec=0.1)

        report['initial_amcl'] = self.amcl_samples[-1][1:]
        report['initial_gt'] = self.gt[max(self.gt)]
        goal = NavigateThroughPoses.Goal()
        start = self.get_clock().now()
        for x, y, yaw in route['poses']:
            target = PoseStamped()
            target.header.frame_id = 'map'
            target.header.stamp = start.to_msg()
            target.pose.position.x = x
            target.pose.position.y = y
            target.pose.orientation.z = math.sin(yaw / 2)
            target.pose.orientation.w = math.cos(yaw / 2)
            goal.poses.append(target)

        report['start_ns'] = start.nanoseconds
        limit = route['time_limit_s']
        end_ns = start.nanoseconds + int(limit * NANOSEC)
        wall_deadline = time.monotonic() + 2 * limit
        print(f'Sent {len(goal.poses)} poses to NavigateThroughPoses', flush=True)
        accepted = self.action.send_goal_async(goal)
        self.wait(accepted.done, process, time.monotonic() + 10, 'Goal response timed out', end_ns)
        self.goal_handle = accepted.result()
        if not self.goal_handle.accepted:
            raise RuntimeError('NavigateThroughPoses rejected the goal')

        completed = self.goal_handle.get_result_async()
        self.wait(completed.done, process, wall_deadline, 'Wall time limit reached', end_ns)
        report['end_ns'] = self.get_clock().now().nanoseconds
        outcome = completed.result()
        report['action_status'] = outcome.status
        report['action_error_code'] = outcome.result.error_code
        report['action_error'] = outcome.result.error_msg

        # Allow the two data topics to deliver samples from the result's time step.
        self.wait(
            lambda: max(self.gt) >= report['end_ns'] and max(self.contacts) >= report['end_ns'],
            process, time.monotonic() + 2, 'Final Webots samples did not arrive',
        )


def evaluate(node, route, report, folder):
    start = report['start_ns']
    end = report['end_ns']
    gt = sorted((stamp, pose) for stamp, pose in node.gt.items() if start <= stamp <= end)
    contacts = sorted(
        (stamp, points) for stamp, points in node.contacts.items() if start <= stamp <= end
    )
    contact_by_stamp = dict(contacts)
    reached = []
    poses = route['poses']
    radius = route['radius_m']
    with (folder / 'trajectory.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('t_s', 'x_m', 'y_m', 'yaw_rad', 'contact_points'))
        for stamp, (x, y, yaw) in gt:
            elapsed = (stamp - start) / NANOSEC
            points = contact_by_stamp.get(stamp)
            writer.writerow((elapsed, x, y, yaw, len(points) if points is not None else ''))
            if len(reached) < len(poses) and math.dist((x, y), poses[len(reached)][:2]) <= radius:
                reached.append(elapsed)

    with (folder / 'contacts.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('t_s', 'x_m', 'y_m', 'z_m'))
        for stamp, points in contacts:
            writer.writerows(((stamp - start) / NANOSEC, *point) for point in points)
    with (folder / 'amcl.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('t_s', 'x_m', 'y_m', 'yaw_rad'))
        writer.writerows(((stamp - start) / NANOSEC, x, y, yaw)
                         for stamp, x, y, yaw in node.amcl_samples if start <= stamp <= end)

    contact_steps = sum(bool(points) for _, points in contacts)
    duration = (end - start) / NANOSEC
    final_error = math.dist(gt[-1][1][:2], poses[-1][:2]) if gt else None
    stamps = [start, *(stamp for stamp, _ in gt), end]
    missing = len({stamp for stamp, _ in gt} ^ contact_by_stamp.keys())
    max_gap = max(b - a for a, b in zip(stamps, stamps[1:]))
    complete = bool(gt) and missing == 0 and max_gap <= MAX_SAMPLE_GAP
    success = (
        report['failure'] is None
        and report['action_status'] == GoalStatus.STATUS_SUCCEEDED
        and report['action_error_code'] == NavigateThroughPoses.Result.NONE
        and len(reached) == len(poses) and final_error is not None and final_error <= radius
        and complete and contact_steps == 0 and duration <= route['time_limit_s']
    )
    report.update({
        'duration_s': duration,
        'reached_s': reached + [None] * (len(poses) - len(reached)),
        'final_error_m': final_error,
        'ground_truth_samples': len(gt),
        'contact_samples': len(contacts),
        'contact_steps': contact_steps,
        'max_sample_gap_s': max_gap / NANOSEC,
        'missing_sample_pairs': missing,
        'complete_samples': complete,
        'success': success,
    })


def stop_launch(process):
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        if process.poll() is not None:
            break
        # SIGINT first goes to ROS launch so it can shut down its children.
        if sig == signal.SIGINT:
            process.send_signal(sig)
        else:
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue


def run_one(args, route, folder):
    folder.mkdir(exist_ok=False)
    report = {
        'route': route, 'mode': args.mode, 'success': False,
        'failure': None, 'action_status': None, 'action_error_code': None,
    }
    cmd = [
        'ros2', 'launch', PACKAGE, 'navigation.launch.py',
        f'mode:={args.mode}', f'gui:={args.gui}', f'use_rviz:={args.use_rviz}',
    ]
    if args.params_file:
        cmd.append(f'params_file:={args.params_file}')
    print(f'{folder.name} $ {" ".join(cmd)}', flush=True)
    node = Experiment()
    try:
        with (folder / 'launch.log').open('w') as log:
            process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                node.run(route, process, report)
            except (RuntimeError, TimeoutError) as error:
                report['failure'] = str(error)
                if node.goal_handle is not None and node.goal_handle.accepted:
                    cancellation = node.goal_handle.cancel_goal_async()
                    try:
                        node.wait(cancellation.done, process, time.monotonic() + 2, 'Cancel timed out')
                    except (RuntimeError, TimeoutError):
                        pass
            finally:
                stop_launch(process)
        if 'start_ns' in report:
            report.setdefault('end_ns', node.get_clock().now().nanoseconds)
            evaluate(node, route, report, folder)
    finally:
        node.destroy_node()
        (folder / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'{folder.name}: {"PASS" if report["success"] else "FAIL"} '
          f'({report.get("duration_s", 0):.2f} s, {report["failure"] or "see summary.json"})',
          flush=True)
    return report['success']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=5, choices=(1, 5))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', choices=('realtime', 'fast'), default='realtime')
    parser.add_argument('--gui', choices=('true', 'false'), default='true')
    parser.add_argument('--use-rviz', choices=('true', 'false'), default='true')
    parser.add_argument('--params-file', type=Path)
    args = parser.parse_args()
    if args.params_file:
        args.params_file = args.params_file.resolve(strict=True)
    args.output.mkdir(parents=True, exist_ok=True)
    folders = [args.output / f'run-{number:02d}' for number in range(1, args.runs + 1)]
    if any(folder.exists() for folder in folders):
        parser.error('Choose a new output directory to preserve existing runs')
    share = Path(get_package_share_directory(PACKAGE))
    route = yaml.safe_load((share / 'config/route.yaml').read_text())

    successes = []
    # A fresh context per launch prevents old action clients, TF and /clock data carrying over.
    for folder in folders:
        rclpy.init()
        try:
            successes.append(run_one(args, route, folder))
        except KeyboardInterrupt:
            return 130
        finally:
            if rclpy.ok():
                rclpy.shutdown()
    return 0 if all(successes) else 1
