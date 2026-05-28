#pragma once
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <vector>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using PointCloud = std::vector<Eigen::Vector4f>;
using Normals = std::vector<Eigen::Vector3f>;

PointCloud parsePointCloud2(const sensor_msgs::msg::PointCloud2 & msg);
PointCloud filterByRange(const PointCloud & cloud, float min_range, float max_range);
PointCloud filterByIntensity(const PointCloud & cloud, float threshold);
PointCloud voxelDownSample(const PointCloud & cloud, float leaf_size);
float maxRange(const sensor_msgs::msg::PointCloud2 & msg);
float minRange(const sensor_msgs::msg::PointCloud2 & msg);
int getNumberOfNans(const PointCloud & cloud);
bool isNewKeyframe(const Eigen::Isometry3d& current_pose,
                    const Eigen::Isometry3d& last_kf_pose,
                    double trans_threshold = 0.5,
                    double rot_threshold_deg = 5.0,
                    bool icp_converged = true,
                    int icp_num_correspondences = 0,
                    double icp_mean_residual = 1e9,
                    int min_keyframe_correspondences = 20,
                    double max_keyframe_residual = 0.5,
                    int frames_since_last_keyframe = 0,
                    int max_frames_threshold = 15,
                    int cloud_id = 0);


