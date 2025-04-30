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
        self.controller = Controller(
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