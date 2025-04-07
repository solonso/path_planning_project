# #!/usr/bin/env python3
# import rospy
# import numpy as np
# from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
# from sensor_msgs import point_cloud2
# from cv_bridge import CvBridge
# import std_msgs.msg
# import tf2_ros
# from geometry_msgs.msg import TransformStamped
# from sensor_msgs.point_cloud2 import read_points
# from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud 
# from octomap_msgs.msg import Octomap

# class DepthToPointCloud:

#     def __init__(self):
#         rospy.init_node('depth_to_pointcloud')
#         self.tf_buffer = tf2_ros.Buffer(rospy.Duration(100))  # Extended buffer
#         self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

#         # Configuration
#         self.max_depth = 3.0  # meters
#         self.queue_size = 1
#         self.publish_rate = 1  # Hz

#         # ROS Setup
#         self.bridge = CvBridge()
        
#         # Subscribers
#         rospy.Subscriber('/turtlebot/kobuki/realsense/depth/image_depth', 
#                         Image, self.depth_callback, queue_size=self.queue_size)
#         rospy.Subscriber('/turtlebot/kobuki/realsense/depth/camera_info',
#                         CameraInfo, self.info_callback, queue_size=self.queue_size)
        
#         # Publishers
#         self.pc_pub = rospy.Publisher('/pointcloud', PointCloud2, queue_size=self.queue_size)
        
#         # For octomap server (standard topic name)
#         self.octomap_pc_pub = rospy.Publisher('/octomap_point_cloud', PointCloud2, queue_size=self.queue_size)

#         # Camera parameters
#         self.camera_info = None
#         self.last_depth_msg = None

#         # Precompute reusable grid (assuming fixed resolution)
#         self.grid_u = None
#         self.grid_v = None
#         self.precompute_done = False

#     def precompute_grid(self, height, width):
#         """Precompute pixel grid once for fixed resolution"""
#         u, v = np.meshgrid(np.arange(width), np.arange(height))
#         self.grid_u = u.astype(np.float32)
#         self.grid_v = v.astype(np.float32)
#         self.precompute_done = True

#     def info_callback(self, msg):
#         """Store camera intrinsics once"""
#         if self.camera_info is None:
#             self.camera_info = msg

#     def depth_callback(self, msg):
#         """Process each incoming depth message"""
#         if self.camera_info is None:
#             rospy.logwarn_once("Waiting for camera info...")
#             return

#         try:
#             # Convert ROS image to OpenCV (fastest way)
#             depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            
#             # Convert to float32 in meters (in-place to save memory)
#             if depth_img.dtype == np.uint16:
#                 depth_img = np.divide(depth_img, 1000.0, dtype=np.float32)
#             elif depth_img.dtype != np.float32:
#                 rospy.logerr(f"Unsupported depth format: {depth_img.dtype}")
#                 return

#             # Precompute grid if not done
#             h, w = depth_img.shape
#             if not self.precompute_done:
#                 self.precompute_grid(h, w)
#                 # Cache camera matrix elements
#                 self.fx = self.camera_info.K[0]
#                 self.fy = self.camera_info.K[4]
#                 self.cx = self.camera_info.K[2]
#                 self.cy = self.camera_info.K[5]

#             # Vectorized operations (2-3x faster than meshgrid)
#             valid_mask = (depth_img > 0) & (depth_img < self.max_depth)
#             z = depth_img
            
#             # Use precomputed grid
#             x = (self.grid_u - self.cx) * z / self.fx
#             y = (self.grid_v - self.cy) * z / self.fy

#             # Stack coordinates efficiently
#             points = np.stack((x[valid_mask], y[valid_mask], z[valid_mask]), axis=-1)
#             points = points.reshape(-1, 3)  # Flatten to Nx3

#             # Create cloud using optimized method
#             cloud = point_cloud2.create_cloud_xyz32(msg.header, points)
            
#             # Publish
#             self.pc_pub.publish(cloud)

#             try:
#                 # Transform cloud to fixed frame (world_ned)
#                 transform = self.tf_buffer.lookup_transform(
#                     "world_ned",  # Target frame from your diagram
#                     msg.header.frame_id,  # Source frame
#                     rospy.Time.now(),  # Use latest available transform
#                     rospy.Duration(0.5)
#                 )
#                 cloud_transformed = do_transform_cloud(cloud, transform)
#                 self.octomap_pc_pub.publish(cloud_transformed)

#             except (tf2_ros.LookupException, tf2_ros.ExtrapolationException) as e:
#                 rospy.logwarn_throttle(1, f"TF error: {str(e)}")
#         except Exception as e:
#             rospy.logerr(f"Processing failed: {str(e)}")

# if __name__ == '__main__':
#     rospy.loginfo("Starting depth_to_pointcloud node...")
#     node = DepthToPointCloud()
#     rospy.spin()