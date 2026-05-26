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
                    double rot_threshold_deg = 5.0);


