# #!/usr/bin/env python
# import rospy
# import numpy as np
# import tf
# from geometry_msgs.msg import Twist, PointStamped
# from nav_msgs.msg import Odometry
# from sensor_msgs.msg import PointCloud2

# class PurePursuitController:
#     def __init__(self, odom_topic, cmd_vel_topic, distance_threshold=0.2):
#         self.path = []
#         self.current_pose = None
#         self.distance_threshold = distance_threshold
#         self.goal_reached = False
#         self.lookahead_distance = 0.15
#         self.linear_velocity = 0.05
#         self.last_valid_goal = None

#         self.cmd_pub = rospy.Publisher(cmd_vel_topic, Twist, queue_size=1)
#         rospy.Subscriber(odom_topic, Odometry, self.odom_callback)

#         self.exploration_cloud_pub = rospy.Publisher('/exploration_cloud_in', PointCloud2, queue_size=1)
#         rospy.Subscriber("/filtered_cloud", PointCloud2, self.cloud_cb, queue_size=1)
#         self.scanning = False
#         self.latest_cloud_msg = None
#         self.waypoint_counter = 0
#         self.lookahead_pub = rospy.Publisher('/pure_pursuit/lookahead_point', PointStamped, queue_size=1)

#     def odom_callback(self, odom):
#         _, _, yaw = tf.transformations.euler_from_quaternion([
#             odom.pose.pose.orientation.x,
#             odom.pose.pose.orientation.y,
#             odom.pose.pose.orientation.z,
#             odom.pose.pose.orientation.w,
#         ])
#         self.current_pose = np.array([
#             odom.pose.pose.position.x,
#             odom.pose.pose.position.y,
#             yaw
#         ])

#     def compute_pure_pursuit(self, x, y, theta):
#         robot_pos = np.array([x, y])
#         min_lookahead = self.lookahead_distance

#         # Cerca il primo punto lungo il path che sia almeno a 'lookahead_distance' dal robot
#         for i in range(len(self.path)):
#             wp = self.path[i]
#             dist = np.linalg.norm(wp - robot_pos)
#             if dist >= min_lookahead:
#                 return wp

#         # Se nessun punto soddisfa la distanza, torna l'ultimo punto del path
#         return self.path[-1]

#     def take_pcl_cbk(self):
#         self.scanning = True
#         rospy.sleep(0.2)
#         self.stitch_cb()
#         self.scanning = False

#     def cloud_cb(self, msg):
#         if self.scanning:
#             self.latest_cloud_msg = msg

#     def stitch_cb(self):
#         if self.scanning and self.latest_cloud_msg is not None:
#             self.exploration_cloud_pub.publish(self.latest_cloud_msg)

#     def update(self):
#         if self.current_pose is None or len(self.path) == 0:
#             return

#         dist_to_goal = np.linalg.norm(self.path[-1] - self.current_pose[:2])
#         if dist_to_goal < self.distance_threshold:
#             self.goal_reached = True
#             self.send_command(0.0, 0.0)
#             return

#         x, y, theta = self.current_pose

#         # 🧹 Skip segments already passed
#         while len(self.path) > 1:
#             segment_vector = self.path[1] - self.path[0]
#             to_robot_vector = self.current_pose[:2] - self.path[0]
#             projection = np.dot(to_robot_vector, segment_vector) / np.linalg.norm(segment_vector)
#             if projection > np.linalg.norm(segment_vector):
#                 rospy.loginfo(f"[FILTER] Skipping passed segment: {self.path[0]} -> {self.path[1]}")
#                 self.path.pop(0)
#             else:
#                 break

#         goal = self.compute_pure_pursuit(x, y, theta)

#         if goal is not None:
#             self.last_valid_goal = goal
#         elif self.last_valid_goal is None:
#             self.send_command(0.0, 0.0)
#             return
#         else:
#             goal = self.last_valid_goal

#         # Pubblica il punto di lookahead
#         lookahead_msg = PointStamped()
#         lookahead_msg.header.stamp = rospy.Time.now()
#         lookahead_msg.header.frame_id = "odom"
#         lookahead_msg.point.x = goal[0]
#         lookahead_msg.point.y = goal[1]
#         lookahead_msg.point.z = 0.0
#         self.lookahead_pub.publish(lookahead_msg)

#         # Trasforma in frame robot
#         dx = goal[0] - x
#         dy = goal[1] - y
#         local_x = np.cos(theta) * dx + np.sin(theta) * dy
#         local_y = -np.sin(theta) * dx + np.cos(theta) * dy

#         if local_x <= 0.001:
#             curvature = 0
#         else:
#             curvature = 2 * local_y / (self.lookahead_distance ** 2)

#         omega = -self.linear_velocity * curvature
#         v = self.linear_velocity

#         print(goal)
#         self.send_command(v, omega)

#         if np.linalg.norm(goal - self.path[0]) < self.distance_threshold:
#             rospy.loginfo(f"[PATH] Waypoint {self.path[0]} reached. Advancing...")
#             self.path.pop(0)
#             self.waypoint_counter += 1
#             if self.waypoint_counter % 6 == 0:
#                 self.send_command(0.0, 0.0)
#                 self.take_pcl_cbk()

#     def send_command(self, v, w):
#         cmd = Twist()
#         cmd.linear.x = np.clip(v, -0.2, 0.2)
#         cmd.angular.z = np.clip(w, -0.5, 0.5)
#         self.cmd_pub.publish(cmd)
#!/usr/bin/env python
import rospy
import numpy as np
from math import atan2, sqrt, sin, cos
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PointStamped
import tf

class PurePursuitNode:
    def __init__(self):
        rospy.init_node("pure_pursuit_node")

        self.lookahead_distance = rospy.get_param("~lookahead_distance", 0.2)
        self.linear_velocity = rospy.get_param("~linear_velocity", 0.2)
        self.max_angular_velocity = rospy.get_param("~max_angular_velocity", 0.3)

        self.pose = None
        self.path = []
        self.current_index = 0

        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.lookahead_pub = rospy.Publisher("/pure_pursuit/lookahead_point", PointStamped, queue_size=1)
        rospy.Subscriber("/turtlebot/kobuki/odom_ground_truth", Odometry, self.odom_callback)
        rospy.Subscriber("/planned_path", Path, self.path_callback)

        rospy.Timer(rospy.Duration(0.1), self.update)
        rospy.loginfo("[PPA] Pure Pursuit node initialized.")

        self.last_target = None

    def odom_callback(self, msg):
        orientation_q = msg.pose.pose.orientation
        _, _, yaw = tf.transformations.euler_from_quaternion([
            orientation_q.x,
            orientation_q.y,
            orientation_q.z,
            orientation_q.w
        ])
        self.pose = {
            "x": msg.pose.pose.position.x,
            "y": msg.pose.pose.position.y,
            "yaw": yaw
        }
        rospy.logdebug(f"[PPA] Received odom: x={self.pose['x']:.2f}, y={self.pose['y']:.2f}, yaw={self.pose['yaw']:.2f}")

    def path_callback(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.current_index = 0
        # rospy.loginfo(f"[PPA] Received path with {len(self.path)} points.")

    def find_lookahead_point(self):
        if self.pose is None or not self.path:
            rospy.logwarn("[PPA] Pose or path not available.")
            return None

        for i in range(self.current_index, len(self.path)):
            wp_x, wp_y = self.path[i]
            dx = wp_x - self.pose["x"]
            dy = wp_y - self.pose["y"]
            d = sqrt(dx**2 + dy**2)
            if d >= self.lookahead_distance:
                rospy.logdebug(f"[PPA] Lookahead point found at index {i}: ({wp_x:.2f}, {wp_y:.2f})")
                self.current_index = i
                return wp_x, wp_y

        rospy.logwarn("[PPA] No suitable lookahead point found. Using last path point.")
        return self.path[-1] if self.path else None

    def update(self, event):
        if self.pose is None:
            rospy.logwarn_throttle(1.0, "[PPA] Waiting for odometry...")
            return
        if not self.path:
            rospy.logwarn_throttle(1.0, "[PPA] Waiting for path...")
            return

        target = self.find_lookahead_point()
        if target is None:
            rospy.logwarn("[PPA] No target found. Stopping robot.")
            self.send_command(0.0, 0.0)
            return

        tx, ty = target
        dx = tx - self.pose["x"]
        dy = ty - self.pose["y"]
        angle_to_target = atan2(dy, dx)
        alpha = angle_to_target - self.pose["yaw"]
        alpha = atan2(sin(alpha), cos(alpha))  # Normalize angle

        omega = 2.0 * self.linear_velocity * sin(alpha) / self.lookahead_distance
        omega = np.clip(omega, -self.max_angular_velocity, self.max_angular_velocity)

        rospy.logdebug(f"[PPA] Target: ({tx:.2f}, {ty:.2f}) | alpha: {alpha:.2f} | omega: {omega:.2f}")
        rospy.loginfo_throttle(2.0, f"[PPA] cmd: v={self.linear_velocity:.2f} m/s, w={omega:.2f} rad/s")

        twist = Twist()
        twist.linear.x = self.linear_velocity
        twist.angular.z = -omega
        self.cmd_pub.publish(twist)

        if self.last_target is None or np.linalg.norm(np.array(self.last_target) - np.array([tx, ty])) > 1e-4:
            pt = PointStamped()
            pt.header.stamp = rospy.Time.now()
            pt.header.frame_id = "map"
            pt.point.x = tx
            pt.point.y = ty
            pt.point.z = 0.0
            self.lookahead_pub.publish(pt)
            self.last_target = (tx, ty)
            rospy.logdebug(f"[PPA] Published new lookahead point: ({tx:.3f}, {ty:.3f})")
        else:
            rospy.logdebug("[PPA] Lookahead point unchanged. Skipping publish.")

    def send_command(self, v, w):
        cmd = Twist()
        cmd.linear.x = np.clip(v, -0.2, 0.2)
        cmd.angular.z = np.clip(w, -0.5, 0.5)
        self.cmd_pub.publish(cmd)

if __name__ == "__main__":
    try:
        PurePursuitNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
