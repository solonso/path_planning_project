import rospy
import py_trees
from geometry_msgs.msg import Twist
import numpy as np

class Explore(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(Explore, self).__init__(name)
        self.cmd_pub = None
        self.rate = None

    def setup(self):
        """
        Called once during the setup phase of the behavior tree.
        """
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.rate = rospy.Rate(10)  # 10 Hz
        return True

    def initialise(self):
        """
        Called each time the behavior is entered.
        """
        rospy.loginfo(f"{self.name}: Initialising rotation behavior.")

    def update(self):
        """
        Called periodically while the behavior is running.
        """
        cmd = Twist()
        cmd.linear.x = 0
        cmd.linear.y = 0
        cmd.linear.z = 0
        cmd.angular.x = 0
        cmd.angular.y = 0
        cmd.angular.z = -0.3

        # Calculate the time required to rotate 360 degrees
        angular_speed = abs(cmd.angular.z)  # radians per second
        rotation_time = 2 * np.pi / angular_speed  # time = angle / speed

        start_time = rospy.Time.now()
        while (rospy.Time.now() - start_time).to_sec() < rotation_time:
            # if self.should_cancel():
            #     rospy.loginfo(f"{self.name}: Rotation canceled.")
            #     return py_trees.common.Status.FAILURE
            self.cmd_pub.publish(cmd)
            self.rate.sleep()

        # Stop the robot after rotation
        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        rospy.loginfo(f"{self.name}: Rotation completed.")
        return py_trees.common.Status.SUCCESS

    def terminate(self, new_status):
        """
        Called when the behavior is stopped or transitions to another state.
        """
        cmd = Twist()
        cmd.angular.z = 0
        self.cmd_pub.publish(cmd)
        rospy.loginfo(f"{self.name}: Terminating behavior.")