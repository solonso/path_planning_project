import rospy
import py_trees
import tf
import numpy as np
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path, Odometry

class FollowPath(py_trees.behaviour.Behaviour):
    def __init__(self, name="FollowPlannedPath"):
        super(FollowPath, self).__init__(name)
        self.controller = PurePursuitController(
            odom_topic="/turtlebot/odom_ground_truth",
            cmd_vel_topic="/turtlebot/kobuki/commands/velocity"
        )
        self.timer = None
        self.path_received = False
        
        
    def initialise(self):
        try:
            rospy.loginfo("[FollowPlannedPath] Waiting for path...")
            msg = rospy.wait_for_message("/turtlebot/planned_path", Path, timeout=5.0)
            self.controller.path = [np.array([p.pose.position.x, p.pose.position.y]) for p in msg.poses]
            self.path_received = True
            rospy.loginfo("[FollowPlannedPath] Path received with {} waypoints.".format(len(self.controller.path)))
            self.timer = rospy.Timer(rospy.Duration(0.1), self.controller_callback)
        except Exception as e:
            rospy.logerr(f"[FollowPlannedPath] Failed to receive path: {e}")
            self.path_received = False

    def controller_callback(self, event):
        self.controller.update()

    def update(self):
        # if not self.check_path_validity_client(self.controller.path):
        #         print("Current path is not valid")
        #         # TODO return failure
        #         self.controller.path = []
        #         self.timer.shutdown()
        #         self.controller.__send_commnd__(0,0)
        if not self.path_received:
            return py_trees.common.Status.FAILURE
        if self.controller.goal_reached:
            rospy.loginfo("[FollowPlannedPath] Goal reached.")
            self.cleanup()
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING

    def terminate(self, new_status):
        self.cleanup()

    def cleanup(self):
        if self.timer:
            self.timer.shutdown()
        self.controller.send_command(0.0, 0.0)
        self.controller.goal_reached = False
        self.controller.path = []

class Controller:
    def __init__(self, odom_topic, cmd_vel_topic, distance_threshold=0.2):
        self.path = []
        self.current_pose = None
        self.distance_threshold = distance_threshold
        self.goal_reached = False

        self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)
        rospy.Subscriber(odom_topic, Odometry, self.odom_callback)
        
        self.exploration_cloud_pub = rospy.Publisher('/exploration_cloud_in', PointCloud2, queue_size=1)
        rospy.Subscriber("/filtered_cloud", PointCloud2, self.cloud_cb, queue_size=1)
        self.scanning = False
        self.latest_cloud_msg = None
        self.waypoint_counter = 0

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

    def move_to_point(self, current, goal, Kv=1.0, Kw=2.0):
        angle_to_goal = np.arctan2(goal[1] - current[1], goal[0] - current[0])
        heading_error = angle_to_goal - current[2]
        heading_error = np.arctan2(np.sin(heading_error), np.cos(heading_error))

        w = Kw * heading_error
        v = 0.0
        if abs(heading_error) < 0.1:
            v = Kv * np.linalg.norm(goal - current[:2])
        return v, -w
    
    def take_pcl_cbk(self):
        self.scanning =True
        rospy.sleep(0.2)
        self.stitch_cb()
        self.scanning =False

    def cloud_cb(self, msg):
        if self.scanning:
            self.latest_cloud_msg = msg

    def stitch_cb(self):
        if self.scanning  and self.latest_cloud_msg is not None:
            rospy.loginfo("Explorer: Stitching and publishing point cloud to OctoMap.")
            self.exploration_cloud_pub.publish(self.latest_cloud_msg) 
     
    def update(self):
        if self.current_pose is None or len(self.path) == 0:
            return 
        next_wp = self.path[0]
        dist = np.linalg.norm(next_wp - self.current_pose[:2])

        if dist < self.distance_threshold:
            self.path.pop(0)
            self.waypoint_counter += 1

            if self.waypoint_counter % 6 == 0:
                self.send_command(0.0, 0.0)
                self.take_pcl_cbk() 

            if len(self.path) == 0:
                self.goal_reached = True
                self.send_command(0.0, 0.0)
                return

        v, w = self.move_to_point(self.current_pose, next_wp)
        self.send_command(v, w)
        

    def send_command(self, v, w):
        cmd = Twist()
        cmd.linear.x = np.clip(v, -0.2, 0.2)
        cmd.angular.z = np.clip(w, -0.5, 0.5)
        self.cmd_pub.publish(cmd)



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
