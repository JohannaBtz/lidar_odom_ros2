#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <fstream>
#include <iomanip>

#include "st180465/point_cloud_utils.hpp"
#include "st180465/lidar_odometry.hpp"

class OdometryNode : public rclcpp::Node
{
public:
  OdometryNode()
  : Node("odometry_node")
  {
    min_range_        = this->declare_parameter("min_range",             1.0);
    max_range_        = this->declare_parameter("max_range",             100.0);
    intensity_thresh_ = this->declare_parameter("intensity_threshold",   0.0);
    voxel_leaf_size_  = this->declare_parameter("voxel_leaf_size",       0.3);
    odom_frame_       = this->declare_parameter("odom_frame",            std::string("odom"));
    cloud_frame_      = this->declare_parameter("cloud_frame",           std::string("os_sensor"));
    dump_to_file_     = this->declare_parameter("dump_to_file",          true);
    dump_path_        = this->declare_parameter("dump_path",             std::string("./estimate.txt"));

    LidarOdometryConfig cfg;
    cfg.min_leaf_size                  = this->declare_parameter("min_leaf_size",                    14);
    cfg.normal_k_neighbors             = this->declare_parameter("normal_k_neighbors",               10);
    cfg.icp_max_iterations             = this->declare_parameter("icp_max_iterations",               20);
    cfg.icp_max_correspondence_dist    = this->declare_parameter("icp_max_correspondence_dist",       2.0);
    cfg.icp_convergence_translation    = this->declare_parameter("icp_convergence_translation",      1.0e-4);
    cfg.icp_convergence_rotation       = this->declare_parameter("icp_convergence_rotation",         1.0e-5);
    cfg.icp_normal_angle_threshold_deg = this->declare_parameter("icp_normal_angle_threshold_deg",   45.0);
    cfg.icp_outlier_dist_threshold     = this->declare_parameter("icp_outlier_dist_threshold",       2.0);

    lidar_odometry_ = LidarOdometry(cfg);

    if (dump_to_file_) {
      dump_file_.open(dump_path_);
      if (!dump_file_.is_open()) {
        RCLCPP_WARN(this->get_logger(), "Could not open dump file: %s", dump_path_.c_str());
        dump_to_file_ = false;
      }
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud", 10);

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/ouster/points", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        processCloud(*msg);
      });
  }

  ~OdometryNode()
  {
    if (dump_file_.is_open()) {
      dump_file_.close();
    }
  }

  void processCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    PointCloud cloud = parsePointCloud2(msg);
    cloud = filterByRange(cloud, min_range_, max_range_);
    cloud = filterByIntensity(cloud, intensity_thresh_);
    cloud = voxelDownSample(cloud, static_cast<float>(voxel_leaf_size_));
    Eigen::Isometry3d pose = lidar_odometry_.registerScan(cloud);

    rclcpp::Time stamp = msg.header.stamp;

    // --- TF2 broadcast ---
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp    = stamp;
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id  = cloud_frame_;
    tf_msg = tf2::eigenToTransform(pose);
    tf_msg.header.stamp    = stamp;       // eigenToTransform doesn't fill stamp/frames
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id  = cloud_frame_;
    tf_broadcaster_->sendTransform(tf_msg);

    // --- TUM file dump ---
    if (dump_to_file_ && dump_file_.is_open()) {
      Eigen::Vector3d    t = pose.translation();
      Eigen::Quaterniond q(pose.rotation());
      dump_file_ << std::fixed << std::setprecision(9)
                 << stamp.seconds()  << " "
                 << t.x() << " " << t.y() << " " << t.z() << " "
                 << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                 << "\n";
    }

    // --- republish cloud in cloud_frame ---
    sensor_msgs::msg::PointCloud2 cloud_msg = msg;
    cloud_msg.header.stamp    = stamp;
    cloud_msg.header.frame_id = cloud_frame_;
    cloud_pub_->publish(cloud_msg);

    // --- trajectory path ---
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header.stamp    = stamp;
    pose_stamped.header.frame_id = odom_frame_;
    Eigen::Vector3d    t = pose.translation();
    Eigen::Quaterniond q(pose.rotation());
    pose_stamped.pose.position.x    = t.x();
    pose_stamped.pose.position.y    = t.y();
    pose_stamped.pose.position.z    = t.z();
    pose_stamped.pose.orientation.x = q.x();
    pose_stamped.pose.orientation.y = q.y();
    pose_stamped.pose.orientation.z = q.z();
    pose_stamped.pose.orientation.w = q.w();

    path_.header = pose_stamped.header;
    path_.poses.push_back(pose_stamped);
    path_pub_->publish(path_);
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr    cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr              path_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster>                 tf_broadcaster_;

  double min_range_, max_range_, intensity_thresh_, voxel_leaf_size_;
  int    min_leaf_size_;
  std::string odom_frame_, cloud_frame_, dump_path_;
  bool   dump_to_file_;

  std::ofstream   dump_file_;
  nav_msgs::msg::Path path_;
  LidarOdometry   lidar_odometry_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdometryNode>());
  rclcpp::shutdown();
  return 0;
}