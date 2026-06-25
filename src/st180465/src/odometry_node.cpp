#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <fstream>
#include <sstream>        // ← ADD
#include <iomanip>
#include <chrono>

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
    cloud_frame_      = this->declare_parameter("cloud_frame",           std::string("os_lidar"));
    dump_to_file_     = this->declare_parameter("dump_to_file",          true);
    dump_path_        = this->declare_parameter("dump_path",             std::string("./estimate.txt"));

    // ↓ ADD
    gt_path_          = this->declare_parameter("ground_truth_path",     std::string(""));

    LidarOdometryConfig cfg;
    cfg.min_leaf_size                  = this->declare_parameter("min_leaf_size",                    14);
    cfg.normal_k_neighbors             = this->declare_parameter("normal_k_neighbors",               10);
    cfg.icp_max_iterations             = this->declare_parameter("icp_max_iterations",               20);
    cfg.icp_max_correspondence_dist    = this->declare_parameter("icp_max_correspondence_dist",       2.0);
    cfg.icp_convergence_translation    = this->declare_parameter("icp_convergence_translation",      1.0e-4);
    cfg.icp_convergence_rotation       = this->declare_parameter("icp_convergence_rotation",         1.0e-5);
    cfg.icp_normal_angle_threshold_deg = this->declare_parameter("icp_normal_angle_threshold_deg",   45.0);
    cfg.icp_outlier_dist_threshold     = this->declare_parameter("icp_outlier_dist_threshold",       2.0);
    cfg.icp_max_correspondence_points        = this->declare_parameter("icp_max_correspondence_points",    6000);
    cfg.keyframe_translation_threshold = this->declare_parameter("keyframe_translation_threshold", 0.05);
    cfg.keyframe_rotation_threshold_deg = this->declare_parameter("keyframe_rotation_threshold_deg", 5.0);
    cfg.min_keyframe_correspondences   = this->declare_parameter("min_keyframe_correspondences",   1000);
    cfg.max_keyframe_residual          = this->declare_parameter("max_keyframe_residual",          0.05);
    cfg.icp_outlier_mad_multiplier     = this->declare_parameter("icp_outlier_mad_multiplier",     3.0);
    cfg.max_frames_threshold = this->declare_parameter("max_frames_threshold", 30);
    cfg.map_voxel_size                    = this->declare_parameter("map_voxel_size",               0.15);
    cfg.map_local_radius                  = this->declare_parameter("map_local_radius",             40.0);   

    lidar_odometry_ = LidarOdometry(cfg);
    std::time_t currentTime = std::time(nullptr);
    char* timeString = std::ctime(&currentTime);
    lidar_odometry_.initializeLogging("icp_log_" + std::string(timeString) + ".txt");

    if (dump_to_file_) {
      dump_file_.open(dump_path_);
      if (!dump_file_.is_open()) {
        RCLCPP_WARN(this->get_logger(), "Could not open dump file: %s", dump_path_.c_str());
        dump_to_file_ = false;
      } else {
        dump_file_ << "# timestamp x y z qx qy qz qw\n";
      }
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // TF listener/buffer to allow checking availability of transforms
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(
        this->get_clock(),
        tf2::durationFromSec(10.0)  // default is only 10s
    );
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

    path_pub_    = this->create_publisher<nav_msgs::msg::Path>("/trajectory",    10);
    // Match subscriber QoS for cloud publisher to ensure reliable delivery
    cloud_pub_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud", 
                                              rclcpp::QoS(rclcpp::KeepLast(10)).best_effort());
    gt_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/ground_truth",  10);
    keyframe_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/keyframe_markers", 10);

    // ↓ ADD — load ground truth file once at startup
    if (!gt_path_.empty()) {
      loadGroundTruth(gt_path_);
    }

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
  "/ouster/points",
  rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        processCloud(*msg);
      });
  }

  ~OdometryNode()
  {
    if (dump_file_.is_open()) dump_file_.close();
  }

  // ↓ ADD — parse file into gt_path_ member
  void loadGroundTruth(const std::string & file_path)
  {
    std::ifstream file(file_path);
    if (!file.is_open()) {
      RCLCPP_WARN(this->get_logger(), "Cannot open ground truth file: %s", file_path.c_str());
      return;
    }

    gt_nav_path_.header.frame_id = odom_frame_;

    std::string line;
    while (std::getline(file, line)) {
      if (line.empty() || line[0] == '#') continue;

      std::istringstream ss(line);
      double ts, x, y, z, qx, qy, qz, qw;
      if (!(ss >> ts >> x >> y >> z >> qx >> qy >> qz >> qw)) {
        RCLCPP_WARN(this->get_logger(), "Skipping malformed line: %s", line.c_str());
        continue;
      }

      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id    = odom_frame_;
      pose.header.stamp       = rclcpp::Time(static_cast<int64_t>(ts * 1e9));
      pose.pose.position.x    = x;
      pose.pose.position.y    = y;
      pose.pose.position.z    = z;
      pose.pose.orientation.x = qx;
      pose.pose.orientation.y = qy;
      pose.pose.orientation.z = qz;
      pose.pose.orientation.w = qw;

      gt_nav_path_.poses.push_back(pose);
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %zu ground truth poses from %s",
                gt_nav_path_.poses.size(), file_path.c_str());
  }

  void processCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    auto t_process_start = std::chrono::steady_clock::now();
    
    PointCloud cloud = parsePointCloud2(msg);
    if (cloud.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received empty or invalid point cloud");
      return;
    }

    cloud = filterByRange(cloud, min_range_, max_range_);
    cloud = filterByIntensity(cloud, intensity_thresh_);
    cloud = voxelDownSample(cloud, static_cast<float>(voxel_leaf_size_));

    if (cloud.empty()) {
      RCLCPP_WARN(this->get_logger(), "Filtered point cloud is empty after preprocessing");
      return;
    }

    auto t_icp_start = std::chrono::steady_clock::now();
    auto result = lidar_odometry_.registerScan(cloud);
    Eigen::Isometry3d pose = result.pose;
    auto t_icp_end = std::chrono::steady_clock::now();
    
    double icp_ms = std::chrono::duration<double, std::milli>(t_icp_end - t_icp_start).count();
    RCLCPP_DEBUG(this->get_logger(), "ICP registration took %.2f ms for %zu points",
                 icp_ms, cloud.size());

    rclcpp::Time stamp = msg.header.stamp;

    // --- TF2 broadcast ---
    // Convert Isometry3d to TransformStamped properly
    geometry_msgs::msg::TransformStamped tf_msg = tf2::eigenToTransform(pose);
    // Now set the correct header and frame IDs
    tf_msg.header.frame_id = odom_frame_;
    tf_msg.child_frame_id  = cloud_frame_;
    tf_msg.header.stamp = stamp;
    RCLCPP_DEBUG(this->get_logger(), "Broadcasting TF: %s -> %s at time %u.%09u",
                 odom_frame_.c_str(), cloud_frame_.c_str(),
                 tf_msg.header.stamp.sec, tf_msg.header.stamp.nanosec);
    tf_broadcaster_->sendTransform(tf_msg);

    // --- TUM file dump ---
    if (dump_to_file_ && dump_file_.is_open()) {
      Eigen::Vector3d    t = pose.translation();
      Eigen::Quaterniond q(pose.rotation());
      dump_file_ << std::fixed << std::setprecision(6)
                 << stamp.seconds()  << " "
                 << t.x() << " " << t.y() << " " << t.z() << " "
                 << q.x() << " " << q.y() << " " << q.z() << " " << q.w()
                 << "\n";
    }

    // --- republish cloud in cloud_frame ---
    sensor_msgs::msg::PointCloud2 cloud_msg = msg;
    cloud_msg.header.stamp    = stamp - rclcpp::Duration::from_seconds(0.05);;
    cloud_msg.header.frame_id = cloud_frame_;
    
    RCLCPP_DEBUG(this->get_logger(), "Publishing cloud: %zu points in frame '%s' at time %d.%09d",
                 cloud_msg.width * cloud_msg.height, cloud_frame_.c_str(),
                 stamp.seconds(), stamp.nanoseconds());
    cloud_pub_->publish(cloud_msg);

    // --- estimated trajectory ---
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header.stamp    = stamp - rclcpp::Duration::from_seconds(0.05);;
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
    RCLCPP_DEBUG(this->get_logger(), "Publishing trajectory with %zu poses", path_.poses.size());
    path_pub_->publish(path_);

    if (result.new_keyframe) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = odom_frame_;
      marker.header.stamp = stamp;
      marker.ns = "keyframes";
      marker.id = static_cast<int>(keyframe_markers_.markers.size());
      marker.type = visualization_msgs::msg::Marker::LINE_LIST;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.orientation.w = 1.0;
      marker.scale.x = 0.02;
      marker.color.r = 1.0f;
      marker.color.g = 0.5f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0f;
      marker.lifetime = rclcpp::Duration(0, 0);

      geometry_msgs::msg::Point center = pose_stamped.pose.position;
      const double size = 0.015;

      geometry_msgs::msg::Point p1;
      geometry_msgs::msg::Point p2;

      p1 = center; p2 = center; p1.x += size; p2.x -= size;
      marker.points.push_back(p1);
      marker.points.push_back(p2);

      p1 = center; p2 = center; p1.y += size; p2.y -= size;
      marker.points.push_back(p1);
      marker.points.push_back(p2);

      p1 = center; p2 = center; p1.z += size; p2.z -= size;
      marker.points.push_back(p1);
      marker.points.push_back(p2);

      keyframe_markers_.markers.push_back(marker);
      keyframe_marker_pub_->publish(keyframe_markers_);
    }

    // ↓ ADD — republish ground truth on every scan so RViz always sees it
    if (!gt_nav_path_.poses.empty()) {
      gt_nav_path_.header.stamp = stamp;
      gt_path_pub_->publish(gt_nav_path_);
    }
    
    // Log total processing time
    auto t_process_end = std::chrono::steady_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(t_process_end - t_process_start).count();
    RCLCPP_DEBUG(this->get_logger(), "Total processing time: %.2f ms", total_ms);
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr    cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr              path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr              gt_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr keyframe_marker_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster>                 tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer>                               tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener>                    tf_listener_;

  double min_range_, max_range_, intensity_thresh_, voxel_leaf_size_;
  std::string odom_frame_, cloud_frame_, dump_path_, gt_path_; // ← ADD gt_path_
  bool   dump_to_file_;

  std::ofstream        dump_file_;
  nav_msgs::msg::Path  path_;
  nav_msgs::msg::Path  gt_nav_path_;
  visualization_msgs::msg::MarkerArray keyframe_markers_;
  LidarOdometry        lidar_odometry_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdometryNode>());
  rclcpp::shutdown();
  return 0;
}