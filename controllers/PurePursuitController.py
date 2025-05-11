#!/usr/bin/env python
import rospy
import numpy as np
import tf
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

class PurePursuitController:
    def __init__(self, odom_topic, cmd_vel_topic, distance_threshold=0.2):
        self.path = []
        self.current_pose = None
        self.distance_threshold = distance_threshold
        self.goal_reached = False
        self.lookahead_distance = 0.2
        self.linear_velocity = 0.2

        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)
        rospy.Subscriber(odom_topic, Odometry, self.odom_callback)

        self.exploration_cloud_pub = rospy.Publisher('/exploration_cloud_in', PointCloud2, queue_size=1)
        rospy.Subscriber("/filtered_cloud", PointCloud2, self.cloud_cb, queue_size=1)
        self.scanning = False
        self.latest_cloud_msg = None
        self.waypoint_counter = 0
        self.lookahead_pub = rospy.Publisher('/pure_pursuit/lookahead_point', PointStamped, queue_size=1)


    def odom_callback(self, odom):
        _, _, yaw = tf.transformations.euler_from_quaternion([
            odom.pose.pose.orientation.x,
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w,
        ])
        self.current_pose = np.array([
            odom.pose.pose.position.x,
            odom.pose.pose.position.y,
            yaw
        ])

    def compute_pure_pursuit(self, x, y, theta):
        # Find lookahead point on the path
        for i in range(len(self.path) - 1):
            p1 = self.path[i]
            p2 = self.path[i + 1]
            d = p2 - p1
            f = p1 - np.array([x, y])
            a = np.dot(d, d)
            b = 2 * np.dot(f, d)
            c = np.dot(f, f) - self.lookahead_distance**2
            disc = b**2 - 4 * a * c
            if disc < 0:
                continue
            sqrt_disc = np.sqrt(disc)
            t1 = (-b - sqrt_disc) / (2 * a)
            t2 = (-b + sqrt_disc) / (2 * a)
            if 0 <= t1 <= 1:
                return p1 + t1 * d
            if 0 <= t2 <= 1:
                return p1 + t2 * d
        return self.path[-1]  # fallback: goal

    def take_pcl_cbk(self):
        self.scanning = True
        rospy.sleep(0.2)
        self.stitch_cb()
        self.scanning = False

    def cloud_cb(self, msg):
        if self.scanning:
            self.latest_cloud_msg = msg

    def stitch_cb(self):
        if self.scanning and self.latest_cloud_msg is not None:
            rospy.loginfo("Explorer: Stitching and publishing point cloud to OctoMap.")
            self.exploration_cloud_pub.publish(self.latest_cloud_msg)

    def update(self):
        if self.current_pose is None or len(self.path) == 0:
            return

        dist_to_goal = np.linalg.norm(self.path[-1] - self.current_pose[:2])
        if dist_to_goal < self.distance_threshold:
            self.goal_reached = True
            self.send_command(0.0, 0.0)
            return

        x, y, theta = self.current_pose
        goal = self.compute_pure_pursuit(x, y, theta)
        goal = self.compute_pure_pursuit(x, y, theta)

        lookahead_msg = PointStamped()
        lookahead_msg.header.stamp = rospy.Time.now()
        lookahead_msg.header.frame_id = "odom"  # oppure "odom", in base al tuo TF
        lookahead_msg.point.x = goal[0]
        lookahead_msg.point.y = goal[1]
        lookahead_msg.point.z = 0.0
        self.lookahead_pub.publish(lookahead_msg)

        dx = goal[0] - x
        dy = goal[1] - y

        # Transform to robot frame
        local_x = np.cos(theta) * dx + np.sin(theta) * dy
        local_y = -np.sin(theta) * dx + np.cos(theta) * dy

        if local_x <= 0.001:
            curvature = 0
        else:
            curvature = 2 * local_y / (self.lookahead_distance ** 2)

        omega = self.linear_velocity * curvature
        v = self.linear_velocity

        self.send_command(v, omega)

        # Optionally: cloud every 6 steps
        if np.linalg.norm(goal - self.path[0]) < self.distance_threshold:
            self.path.pop(0)
            self.waypoint_counter += 1
            if self.waypoint_counter % 6 == 0:
                self.send_command(0.0, 0.0)
                self.take_pcl_cbk()

    def send_command(self, v, w):
        cmd = Twist()
        cmd.linear.x = np.clip(v, -0.2, 0.2)
        cmd.angular.z = np.clip(w, -0.5, 0.5)
        self.cmd_pub.publish(cmd)
