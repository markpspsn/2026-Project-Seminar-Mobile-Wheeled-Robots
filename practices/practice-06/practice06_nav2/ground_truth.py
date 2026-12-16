"""Publish the Webots clock, exact robot pose and obstacle contacts every step."""

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TransformStamped
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_matrix


class GroundTruth:
    def init(self, webots_node, properties):
        self.supervisor = webots_node.robot
        self.robot = self.supervisor.getFromDef('TURTLEBOT')
        self.obstacles = [
            self.supervisor.getFromDef(name) for name in (
                'DIGIT_ONE', 'DIGIT_ZERO', 'WALL_EAST', 'WALL_WEST', 'WALL_NORTH', 'WALL_SOUTH',
            )
        ]
        if self.robot is None or any(node is None for node in self.obstacles):
            raise RuntimeError('Webots scene is missing a robot, digit or wall DEF')

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('ground_truth')
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.position = self.node.create_publisher(PoseStamped, '/ground_truth/pose', 50)
        self.contacts = self.node.create_publisher(PoseArray, '/ground_truth/contacts', 50)
        self.tf = TransformBroadcaster(self.node)

    def obstacle_contacts(self):
        # Webots reports the same ODE point for both solids in a contact.
        robot_points = {tuple(contact.point) for contact in self.robot.getContactPoints(True)}
        obstacle_points = {
            tuple(contact.point)
            for obstacle in self.obstacles for contact in obstacle.getContactPoints(True)
        }
        return sorted(robot_points & obstacle_points)

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        stamp = Time(seconds=self.supervisor.getTime()).to_msg()
        self.clock.publish(Clock(clock=stamp))

        matrix = np.array(self.robot.getPose()).reshape(4, 4)
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, matrix[:3, 3])
        rotation = pose.pose.orientation
        rotation.x, rotation.y, rotation.z, rotation.w = map(float, quaternion_from_matrix(matrix))
        self.position.publish(pose)

        transform = TransformStamped()
        transform.header = pose.header
        transform.child_frame_id = 'base_link_gt'
        transform.transform.translation.x = pose.pose.position.x
        transform.transform.translation.y = pose.pose.position.y
        transform.transform.translation.z = pose.pose.position.z
        transform.transform.rotation = rotation
        self.tf.sendTransform(transform)

        contacts = PoseArray(header=pose.header)
        for x, y, z in self.obstacle_contacts():
            point = Pose()
            point.position.x, point.position.y, point.position.z = x, y, z
            point.orientation.w = 1.0
            contacts.poses.append(point)
        self.contacts.publish(contacts)
