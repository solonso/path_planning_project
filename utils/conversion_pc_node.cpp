#include <ros/ros.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/PointCloud2.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>

using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

class CompressedToPointCloud {
public:
  CompressedToPointCloud(ros::NodeHandle& nh) {
    // Subscribers
    img_sub_.subscribe(nh, "/turtlebot/kobuki/realsense/depth/image_rect_raw/compressedDepth", 1);  // don't subscribe raw transport :contentReference[oaicite:3]{index=3}
    info_sub_.subscribe(nh, "/turtlebot/kobuki/realsense/depth/camera_info", 1);

    // Synchronize topics
    sync_.reset(new message_filters::TimeSynchronizer<
                sensor_msgs::CompressedImage, sensor_msgs::CameraInfo>(
                  img_sub_, info_sub_, 10));

    sync_->registerCallback(
      boost::bind(&CompressedToPointCloud::callback, this, _1, _2));

    // Publisher
    pc_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/point_cloud", 1);
  }

private:
  void callback(const sensor_msgs::CompressedImageConstPtr& img_msg,
                const sensor_msgs::CameraInfoConstPtr& info_msg)
  {
    // 1. Decompress depth image to cv::Mat (16UC1)
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(
        img_msg, sensor_msgs::image_encodings::TYPE_16UC1);
    } catch (cv_bridge::Exception& e) {
      ROS_ERROR("cv_bridge exception: %s", e.what());
      return;
    }

    const cv::Mat& depth = cv_ptr->image;
    // 2. Extract intrinsics
    double fx = info_msg->K[0];  // focal x :contentReference[oaicite:4]{index=4}
    double fy = info_msg->K[4];  // focal y
    double cx = info_msg->K[2];  // center x
    double cy = info_msg->K[5];  // center y

    // 3. Create PCL point cloud
    PointCloud::Ptr cloud(new PointCloud);
    cloud->header.frame_id = info_msg->header.frame_id;
    cloud->height = depth.rows;
    cloud->width = depth.cols;
    cloud->is_dense = false;
    cloud->points.resize(cloud->height * cloud->width);

    // 4. Project each pixel
    #pragma omp parallel for
    for (int v = 0; v < depth.rows; ++v) {
      for (int u = 0; u < depth.cols; ++u) {
        std::size_t idx = v * depth.cols + u;
        uint16_t d = depth.at<uint16_t>(v,u);
        pcl::PointXYZ& pt = cloud->points[idx];
        if (d == 0) {
          pt.x = pt.y = pt.z = std::numeric_limits<float>::quiet_NaN();
        } else {
          float z = d * 0.001f;  // depth scale: mm → m :contentReference[oaicite:5]{index=5}
          pt.x = (u - cx) * z / fx;
          pt.y = (v - cy) * z / fy;
          pt.z = z;
        }
      }
    }

    // 5. Publish
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(*cloud, output);
    output.header.stamp = img_msg->header.stamp;
    pc_pub_.publish(output);
  }

  message_filters::Subscriber<sensor_msgs::CompressedImage> img_sub_;
  message_filters::Subscriber<sensor_msgs::CameraInfo>    info_sub_;
  std::shared_ptr<
    message_filters::TimeSynchronizer<
      sensor_msgs::CompressedImage, sensor_msgs::CameraInfo>> sync_;
  ros::Publisher pc_pub_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "compressed_to_pointcloud");
  ros::NodeHandle nh;
  CompressedToPointCloud node(nh);
  ros::spin();
  return 0;
}
