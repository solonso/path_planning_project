#!/usr/bin/env python
import rospy
import tf
from geometry_msgs.msg import PoseArray,PoseStamped
from visualization_msgs.msg import Marker, MarkerArray

class Visualizer:
    def __init__(self):
        self.marker_pub = rospy.Publisher("/nbv_candidates", MarkerArray, queue_size=100)
        self.nbv_goal_pub = rospy.Publisher("/nbv_goal_pose", MarkerArray, queue_size=100)
        rospy.Subscriber("/nbv_candidates_data", PoseArray, self.cbk_candidates)
        rospy.Subscriber("/nbv_selected_pose", PoseStamped, self.cbk_selected_pose)

    def cbk_candidates(self, msg):
        markers = MarkerArray()
        for i, pose in enumerate(msg.poses):
            m = Marker()
            m.header = msg.header
            m.ns = "candidates"
            m.id = i
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose = pose
            m.scale.x = 0.15
            m.scale.y = 0.02
            m.scale.z = 0.01
            m.color.r = 0.0
            m.color.g = 0.0
            m.color.b = 1
            m.color.a = 0.3
            m.lifetime = rospy.Duration(5.0)
            m.frame_locked = False
            markers.markers.append(m)
        self.marker_pub.publish(markers)
        
    def cbk_selected_pose(self, msg):
        marker = Marker()
        marker.header = msg.header
        marker.ns = "selected_pose"
        marker.id = 0
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose = msg.pose
        marker.scale.x = 0.25
        marker.scale.y = 0.05
        marker.scale.z = 0.01
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime = rospy.Duration(0)
        self.nbv_goal_pub.publish(MarkerArray(markers=[marker]))

if __name__ == "__main__":
    rospy.init_node("visualizer")
    vis = Visualizer()
    rospy.spin()
