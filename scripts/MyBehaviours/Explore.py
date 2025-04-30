import rospy
import py_trees
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import Bool
import numpy as np

class Explore(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(Explore, self).__init__(name)
        self.cmd_pub = None
        self.rate = None
        # self.bridge_pub =  rospy.Publisher("/bridge_activation", Bool, queue_size=1, latch=True)
        self.stitch_time = rospy.get_param("~stitch_time", 2)     # How often to stitch while scanning
        self.exploration_cloud_pub = rospy.Publisher('/exploration_cloud_in', PointCloud2, queue_size=1)
        rospy.Timer(rospy.Duration(self.stitch_time), self.stitch_cb)

        self.sub = rospy.Subscriber("/filtered_cloud", PointCloud2, self.cloud_cb, queue_size=1)
        self.latest_cloud_msg = None
        self.scanning = False


        self.grid_map_sub = rospy.Subscriber("/projected_map", OccupancyGrid, self._cbk_grid_map)
        self.projected_scan =  rospy.Publisher('/projected_scan', OccupancyGrid, queue_size=1)
        self.last_projected_scan = None

    def setup(self):
        """
        Called once during the setup phase of the behavior tree.
        """
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.rate = rospy.Rate(10)  # 10 Hz
    
    def _cbk_grid_map(self, msg):
        self.last_projected_scan = msg

    def cloud_cb(self, msg):
        if self.scanning:
            self.latest_cloud_msg = msg

    def stitch_cb(self, event):
        if self.scanning  and self.latest_cloud_msg is not None:
            rospy.loginfo("Explorer: Stitching and publishing point cloud to OctoMap.")
            self.exploration_cloud_pub.publish(self.latest_cloud_msg) 
     
    def initialise(self):
        """
        Called each time the behavior is entered.
        """
        rospy.loginfo(f"{self.name}: Initialising rotation behavior.")
    
    def update(self):
        """
        Called periodically while the behavior is running.
        Performs segmented 360° rotation, publishing a scan every 72°.
        """
        cmd = Twist()
        cmd.angular.z = -0.5  # Negative for clockwise rotation
        angular_speed = abs(cmd.angular.z)
        angle_step = 2 * np.pi / 5  # 72 degrees in radians
        step_duration = angle_step / angular_speed

        rospy.loginfo(f"{self.name}: Starting segmented 360° rotation with 5 scans.")
        self.scanning = True
        # self.bridge_pub.publish(True)  # Uncomment if using point cloud bridge

        for i in range(5):
            rospy.loginfo(f"{self.name}: Rotating to segment {i+1}/5.")
            start_time = rospy.Time.now()

            # Rotate for step_duration
            while not rospy.is_shutdown() and (rospy.Time.now() - start_time).to_sec() < step_duration:
                self.cmd_pub.publish(cmd)
                self.rate.sleep()

            # Stop briefly before publishing scan
            stop_cmd = Twist()
            self.cmd_pub.publish(stop_cmd)
            rospy.sleep(0.5)

            # Publish scan
            if self.last_projected_scan is not None:
                self.projected_scan.publish(self.last_projected_scan)
                rospy.loginfo(f"{self.name}: Published projected scan for segment {i+1}/5.")
            else:
                rospy.logwarn(f"{self.name}: No projected scan available for segment {i+1}/5.")

        self.scanning = False
        rospy.set_param("/scan_mode", False)
        # self.bridge_pub.publish(False)  # Uncomment if using point cloud bridge

        # Final stop
        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        rospy.sleep(0.5)

        rospy.loginfo(f"{self.name}: Segmented rotation completed.")
        return py_trees.common.Status.SUCCESS
            
    # def update(self):
    #     """
    #     Called periodically while the behavior is running.
    #     """
    #     cmd = Twist()
    #     cmd.angular.z = -0.5

    #     angular_speed = abs(cmd.angular.z)
    #     rotation_time = 2 * np.pi / angular_speed  # time for 360°
    #     # self.bridge_pub.publish(True)  # Activate the point cloud bridge
    #     rospy.loginfo(f"{self.name}: Activated point cloud bridge.")
    #     start_time = rospy.Time.now()
    #     rospy.loginfo(f"{self.name}: Starting rotation for {rotation_time:.2f} seconds.")
    #     self.scanning =True
        
    #     while (rospy.Time.now() - start_time).to_sec() < rotation_time:
    #         self.cmd_pub.publish(cmd)
    #         self.rate.sleep()
    #     self.projected_scan.publish(self.last_projected_scan)

    #     self.scanning = False
    #     rospy.loginfo(f"{self.name}: Deactivated point cloud bridge.")
    #     # self.bridge_pub.publish(False)  # Deactivate the point cloud bridge
    #     cmd.angular.z = 0
    #     self.cmd_pub.publish(cmd)
    #     rospy.loginfo(f"{self.name}: Rotation completed.")
    #     return py_trees.common.Status.SUCCESS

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

    # Optional: run multiple ticks in a loop (only needed if behavior requires ticking)
    # Uncomment the following if you want to keep ticking it:
    while not rospy.is_shutdown():
        explore.tick_once()
        rospy.sleep(15)