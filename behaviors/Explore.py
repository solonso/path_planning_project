#!/usr/bin/env python
import rospy
import py_trees
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import Bool
import numpy as np
import tf

class Explore(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(Explore, self).__init__(name)
        self.cmd_pub = None
        self.rate = None
        # self.bridge_pub =  rospy.Publisher("/bridge_activation", Bool, queue_size=1, latch=True)
        self.stitch_time = rospy.get_param("~stitch_time", 2)     # How often to stitch while scanning
        self.exploration_cloud_pub = rospy.Publisher('/exploration_cloud_in', PointCloud2, queue_size=1)
        rospy.Timer(rospy.Duration(self.stitch_time), self.stitch_cb)

        self.sub = rospy.Subscriber("/filtered_cloud", PointCloud2, self._cb_cloud, queue_size=1)
        self.latest_cloud_msg = None
        self.scanning = False


        self.grid_map_sub = rospy.Subscriber("/projected_map", OccupancyGrid, self._cb_grid_map)
        self.projected_scan =  rospy.Publisher('/projected_scan', OccupancyGrid, queue_size=1)
        self.last_projected_scan = None

        self.odom_sub = rospy.Subscriber('/turtlebot/odom_ground_truth', Odometry, self._cb_odom, queue_size=1)
        self.current_pose = None

    def setup(self):
        """
        Called once during the setup phase of the behavior tree.
        """
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.rate = rospy.Rate(10)  # 10 Hz
    
    def _cb_grid_map(self, msg):
        self.last_projected_scan = msg

    def _cb_cloud(self, msg):
        if self.scanning:
            self.latest_cloud_msg = msg

    def _cb_odom(self, odom):
        _, _, yaw = tf.transformations.euler_from_quaternion([odom.pose.pose.orientation.x, 
                                                              odom.pose.pose.orientation.y,
                                                              odom.pose.pose.orientation.z,
                                                              odom.pose.pose.orientation.w])

        # Store current position (x, y, yaw) as a np.array in self.current_pose var.
        self.current_pose = np.array([(odom.pose.pose.position.x), 
                                      (odom.pose.pose.position.y), 
                                      yaw])

    def stitch_cb(self, event):
        if self.scanning  and self.latest_cloud_msg is not None:
            rospy.loginfo("Explorer: Stitching and publishing point cloud to OctoMap.")
            self.exploration_cloud_pub.publish(self.latest_cloud_msg) 
     
    def initialise(self):
        """
        Called each time the behavior is entered.
        """
        rospy.loginfo(f"{self.name}: Initialising rotation behavior.")

    def shortest_angular_distance(self, from_angle, to_angle):
        return np.arctan2(np.sin(to_angle - from_angle), np.cos(to_angle - from_angle))

    
    def update(self):
        """
        Called periodically while the behavior is running.
        Performs segmented 360° rotation, publishing a scan every 72° based on actual yaw.
        """
        
        if self.current_pose is None:
            rospy.logwarn(f"{self.name}: No pose information available yet.")
            return py_trees.common.Status.RUNNING

        rospy.loginfo(f"{self.name}: Starting segmented 360° rotation with 5 scans.")
        self.scanning = True

        cmd = Twist()
        cmd.angular.z = 0.3  # Positive for counter-clockwise
        angle_step = 2 * np.pi / 5  # 72 degrees in radians
        max_total_rotation_time = 30  # seconds (max allowed time to complete full scan)

        start_yaw = self.current_pose[2]
        target_angles = [(start_yaw + angle_step * (i + 1)) % (2 * np.pi) for i in range(5)]
        start_time = rospy.Time.now()

        for i, target_angle in enumerate(target_angles):
            if rospy.is_shutdown():
                return py_trees.common.Status.FAILURE
            rospy.loginfo(f"{self.name}: Rotating to segment {i+1}/5 with target yaw: {np.degrees(target_angle):.2f}°.")

            while not rospy.is_shutdown():
                current_yaw = self.current_pose[2]
                angle_diff = self.shortest_angular_distance(current_yaw, target_angle)

                if abs(angle_diff) < 0.05:  # 0.05 rad tolerance (~2.8 deg)
                    break

                if (rospy.Time.now() - start_time).to_sec() > max_total_rotation_time:
                    rospy.logerr(f"{self.name}: Timeout while rotating to segment {i+1}/5.")
                    self.cmd_pub.publish(Twist())  # stop
                    self.scanning = False
                    return py_trees.common.Status.FAILURE

                self.cmd_pub.publish(cmd)
                self.rate.sleep()

            # Stop briefly before publishing scan
            self.cmd_pub.publish(Twist())
            rospy.sleep(0.5)

            # Publish projected scan
            if self.last_projected_scan is not None:
                self.projected_scan.publish(self.last_projected_scan)
                rospy.loginfo(f"{self.name}: Published projected scan for segment {i+1}/5.")
            else:
                rospy.logwarn(f"{self.name}: No projected scan available for segment {i+1}/5.")

        self.scanning = False
        rospy.set_param("/scan_mode", False)
        self.cmd_pub.publish(Twist())
        rospy.sleep(0.5)

        rospy.loginfo(f"{self.name}: Segmented rotation completed.")
        return py_trees.common.Status.SUCCESS


    def terminate(self, new_status):
        """
        Called when the behavior is stopped or transitions to another state.
        """
        cmd = Twist()
        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        rospy.loginfo(f"{self.name}: Terminating behavior.")


if __name__ == '__main__':
    rospy.init_node('explore')
    # Create behavior instance
    explore = Explore(name="Explore360")

    # Run setup
    explore.setup()
    # Run one full tick manually
    # explore.tick_once()
    rospy.sleep(100)
    # Optional: run multiple ticks in a loop (only needed if behavior requires ticking) 
    while not rospy.is_shutdown():
        explore.tick_once()
        rospy.sleep(15)