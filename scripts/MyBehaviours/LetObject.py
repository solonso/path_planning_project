import rospy
import rospkg
from std_srvs.srv import Trigger, TriggerRequest
import py_trees
import numpy as np
from geometry_msgs.msg import PoseStamped,Twist
from sensor_msgs.msg import Imu
import tf


# Behavior for calling `let_object`
class LetObject(py_trees.behaviour.Behaviour):
    def __init__(self, name):
        super(LetObject, self).__init__(name)
        self.cmd_pub = rospy.Publisher("/turtlebot/kobuki/commands/velocity", Twist, queue_size=1)
        self.blackboard = self.attach_blackboard_client(name=self.name)
        self.blackboard.register_key("haveObj", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key("goals", access=py_trees.common.Access. WRITE)
        self.imu_sub = rospy.Subscriber("/turtlebot/kobuki/sensors/imu_data", Imu, self.imu_callback)
        self.current_yaw = None 
        self.rate = rospy.Rate(10)  

    def imu_callback(self, msg):
        quaternion = (
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        )
        # Convert quaternion to Euler angles (roll, pitch, yaw)
        (roll, pitch, yaw) = tf.transformations.euler_from_quaternion(quaternion)
        
        # Store the yaw value for further use
        self.current_yaw = yaw
        # rospy.loginfo("Current Yaw: {:.3f}".format(yaw))

    def setup(self):
        self.logger.debug("  %s [LetObject::setup()]" % self.name)
        rospy.wait_for_service("/manage_objects/let_object")
        try:
            self.server = rospy.ServiceProxy("/manage_objects/let_object", Trigger)
            self.logger.debug("  %s [LetObject::setup() Server connected!]" % self.name)
        except rospy.ServiceException as e:
            self.logger.debug("  %s [LetObject::setup() ERROR!]" % self.name)

    def initialise(self):
        self.logger.debug("  %s [LetObject::initialise()]" % self.name)

    def mover_back(self):
        cmd=Twist()
        cmd.linear.x = 0 
        cmd.linear.y = 0
        cmd.linear.z = 0
        cmd.angular.x = 0
        cmd.angular.y = 0
        cmd.angular.z =0
        self.cmd_pub.publish(cmd)
        cmd.linear.x = -0.3 
        self.cmd_pub.publish(cmd)
        rospy.sleep(1)
        cmd.linear.x=0
        self.cmd_pub.publish(cmd)

    def mover_forward(self):
        cmd=Twist()
        cmd.linear.x = 0 
        cmd.linear.y = 0
        cmd.linear.z = 0
        cmd.angular.x = 0
        cmd.angular.y = 0
        cmd.angular.z =0
        self.cmd_pub.publish(cmd)
        cmd.linear.x = 0.2 
        self.cmd_pub.publish(cmd)
        rospy.sleep(1)
        cmd.linear.x=0
        self.cmd_pub.publish(cmd)
 
    def orient_to_ref(self, ref_yaw, tolerance=0.1):
        """Rotate the robot to a target yaw angle using IMU data."""
        if self.current_yaw is None:
            rospy.logwarn("No IMU data available for orientation!")
            return False

        cmd = Twist()
        Kp = 1.2  # Reduce if overshooting
        max_ang_speed = 0.3  # Limit speed to avoid instability
        min_ang_speed = 0.05  # Ensure some rotation if error is small

        try:
            while not rospy.is_shutdown():
                # Compute shortest rotation error
                error = ref_yaw - self.current_yaw

                # Normalize error to range [-π, π]
                error = (error + np.pi) % (2 * np.pi)  
                
                rospy.loginfo(f"Yaw Error: {error:.3f} rad")

                # Stop if within tolerance
                if abs(error) <= tolerance:
                    rospy.loginfo("Orientation reached!")
                    break

                # Determine angular velocity direction
                angular_speed = np.clip(Kp * error, -max_ang_speed, max_ang_speed)

                # Avoid getting stuck in very low-speed oscillations
                if abs(angular_speed) < min_ang_speed:
                    angular_speed = np.sign(angular_speed) * min_ang_speed

                # Apply rotation
                cmd.angular.z = angular_speed
                self.cmd_pub.publish(cmd)
                self.rate.sleep()

        finally:
            # Ensure the robot stops completely
            cmd.angular.z = 0
            self.cmd_pub.publish(cmd)
        

    def update(self):
        try:
            self.logger.debug(
                "  {}: call service /manage_objects/let_object".format(self.name)
            )
            if self.blackboard.haveObj:
                print("holding object")
                ref_yaw =0
                self.orient_to_ref(ref_yaw)
                self.mover_forward() 
                resp = self.server(TriggerRequest())
                if resp.success:
                    self.mover_back()
                    self.blackboard.haveObj = False
                    return py_trees.common.Status.SUCCESS
            else:
                return py_trees.common.Status.FAILURE
        except:
            self.logger.debug(
                "  {}: Error calling service /manage_objects/let_object".format(
                    self.name
                )
            )
            return py_trees.common.Status.FAILURE

    def terminate(self, new_status):
        self.logger.debug(
            "  %s [LetObject::terminate().terminate()][%s->%s]"
            % (self.name, self.status, new_status)
        )
