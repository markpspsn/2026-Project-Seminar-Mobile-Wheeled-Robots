"""Drive identical circles using simulation time after the recorder is ready."""

import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


BAG_TOPICS = ('/tf', '/tf_static', '/map', '/cmd_vel')
RECORDER_NAME = 'practice05_recorder'
DRIVE_SECONDS = 319.0
SETTLE_SECONDS = 2.0
MAP_SECONDS = 12.0


class Drive(Node):
    def __init__(self):
        super().__init__('practice05_drive')
        self.velocity = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.map_subscription = self.create_subscription(
            OccupancyGrid, '/map', self.receive_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.lifecycle = self.create_client(
            ManageLifecycleNodes, '/lifecycle_manager_slam/manage_nodes',
        )
        self.last_map_time = None
        self.ready_since = None
        self.start = None
        self.stop = None
        self.stop_wall_time = None
        self.shutdown_request = None
        self.finished = False
        self.create_timer(0.1, self.tick)

    def receive_map(self, message):
        if message.info.width and message.info.height:
            self.last_map_time = self.get_clock().now().nanoseconds / 1e9

    def ready(self):
        commands = self.get_subscriptions_info_by_topic('/cmd_vel')
        if not any(endpoint.node_name == 'diffdrive_controller' for endpoint in commands):
            return False
        return self.last_map_time is not None and all(
            any(endpoint.node_name == RECORDER_NAME
                for endpoint in self.get_subscriptions_info_by_topic(topic))
            for topic in BAG_TOPICS
        )

    def tick(self):
        stamp = self.get_clock().now()
        now = stamp.nanoseconds / 1e9
        if self.start is None:
            if not self.ready():
                self.ready_since = None
                return
            if self.ready_since is None:
                self.ready_since = now
                return
            if now - self.ready_since < SETTLE_SECONDS:
                return
            self.start = now
            self.get_logger().info(f'Starting the four laps at {now:.2f} s of simulation time')

        moving = now - self.start < DRIVE_SECONDS
        command = TwistStamped()
        command.header.stamp = stamp.to_msg()
        command.header.frame_id = 'base_link'
        if moving:
            command.twist.linear.x = 0.176
            command.twist.angular.z = 0.08
        self.velocity.publish(command)

        if moving:
            return
        if self.stop is None:
            self.stop = now
            self.stop_wall_time = time.monotonic()
            self.get_logger().info(f'Motion stopped at {now:.2f} s; recording the final map')
        if now - self.stop < MAP_SECONDS or self.last_map_time <= self.stop:
            return
        if self.shutdown_request is None and self.lifecycle.service_is_ready():
            request = ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN)
            self.shutdown_request = self.lifecycle.call_async(request)
        if self.shutdown_request is not None and self.shutdown_request.done():
            if not self.shutdown_request.result().success:
                self.get_logger().warn('Lifecycle manager could not stop all managed nodes')
            self.finished = True


def main():
    rclpy.init()
    node = Drive()
    startup_deadline = time.monotonic() + 120
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.5)
            if node.start is None and time.monotonic() > startup_deadline:
                raise RuntimeError('Controller, SLAM map, or rosbag recorder did not become ready')
            if node.stop_wall_time is not None and time.monotonic() > node.stop_wall_time + 30:
                if node.last_map_time <= node.stop:
                    raise RuntimeError('SLAM did not publish a final map after stopping')
                node.get_logger().warn('The final map is available but lifecycle shutdown timed out')
                break
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
