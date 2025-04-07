#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from sensor_msgs import point_cloud2
from cv_bridge import CvBridge
import std_msgs.msg

class DepthToPointCloud:
    def __init__(self):
        rospy.init_node('depth_to_pointcloud')

        # Configuration
        self.max_depth = 3.0  # meters
        self.queue_size = 1    # Minimize latency

        # ROS Setup
        self.bridge = CvBridge()
        
        # Subscribers
        rospy.Subscriber('/turtlebot/kobuki/realsense/depth/image_depth', 
                        Image, self.depth_callback, queue_size=self.queue_size)
        rospy.Subscriber('/turtlebot/kobuki/realsense/depth/camera_info',
                        CameraInfo, self.info_callback, queue_size=self.queue_size)
        
        # Publisher
        self.pc_pub = rospy.Publisher('/pointcloud', PointCloud2, queue_size=self.queue_size)


        # Camera parameters
        self.camera_info = None
        self.last_depth_msg = None

    def info_callback(self, msg):
        """Store camera intrinsics once"""
        if self.camera_info is None:
            self.camera_info = msg
            rospy.loginfo("Received camera info")

    def depth_callback(self, msg):
        """Process each incoming depth message"""
        if self.camera_info is None:
            rospy.logwarn_once("Waiting for camera info...")
            return

        try:
            # Convert ROS image to OpenCV
            depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            
            # Validate image type
            if depth_img.dtype == np.uint16:
                depth_img = depth_img.astype(np.float32) / 1000.0  # mm to meters
            elif depth_img.dtype != np.float32:
                rospy.logerr(f"Unsupported depth format: {depth_img.dtype}")
                return

            # Filter invalid depths
            depth_img = np.nan_to_num(depth_img, nan=0.0)
            valid_mask = (depth_img > 0) & (depth_img < self.max_depth)

            # Generate 3D points
            height, width = depth_img.shape
            u, v = np.meshgrid(np.arange(width), np.arange(height))
            z = depth_img
            x = (u - self.camera_info.K[2]) * z / self.camera_info.K[0]  # (u - cx) * z / fx
            y = (v - self.camera_info.K[5]) * z / self.camera_info.K[4]  # (v - cy) * z / fy

            # Create point cloud
            points = np.column_stack((x[valid_mask], y[valid_mask], z[valid_mask]))

            # Prepare PointCloud2 message
            header = std_msgs.msg.Header()
            header.stamp = msg.header.stamp  # Critical for synchronization
            header.frame_id = msg.header.frame_id

            fields = [
                PointField('x', 0, PointField.FLOAT32, 1),
                PointField('y', 4, PointField.FLOAT32, 1),
                PointField('z', 8, PointField.FLOAT32, 1)
            ]

            # Publish immediately
            self.pc_pub.publish(point_cloud2.create_cloud(header, fields, points))
            
        except Exception as e:
            rospy.logerr(f"Processing failed: {str(e)}")

if __name__ == '__main__':
    node = DepthToPointCloud()
    rospy.spin()