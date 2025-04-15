import rospy
import py_trees
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
import numpy as np

class Explore(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(Explore, self).__init__(name)
        self.cmd_pub = None
        self.rate = None
        self.bridge_pub = None

    def setup(self):
        """
        Called once during the setup phase of the behavior tree.
        """
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.bridge_pub = rospy.Publisher("/bridge_activation", Bool, queue_size=1, latch=True)
        self.rate = rospy.Rate(10)  # 10 Hz
    
    def initialise(self):
        """
        Called each time the behavior is entered.
        """
        rospy.loginfo(f"{self.name}: Initialising rotation behavior.")
        self.bridge_pub.publish(True)  # Activate the point cloud bridge
        rospy.loginfo(f"{self.name}: Activated point cloud bridge.")
            
    def update(self):
        """
        Called periodically while the behavior is running.
        """
        cmd = Twist()
        cmd.angular.z = -0.5

        angular_speed = abs(cmd.angular.z)
        rotation_time = 2 * np.pi / angular_speed  # time for 360°

        start_time = rospy.Time.now()
        rospy.loginfo(f"{self.name}: Starting rotation for {rotation_time:.2f} seconds.")

        while (rospy.Time.now() - start_time).to_sec() < rotation_time:
            self.cmd_pub.publish(cmd)
            self.rate.sleep()

        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        rospy.loginfo(f"{self.name}: Rotation completed.")
        self.bridge_pub.publish(False)  # Deactivate the point cloud bridge
        rospy.loginfo(f"{self.name}: Deactivated point cloud bridge.")

        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called when the behavior is stopped or transitions to another state.
        """
        cmd = Twist()
        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        rospy.loginfo(f"{self.name}: Terminating behavior.")