#include "st180465/point_cloud_utils.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <iostream>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <algorithm>
#include <string>
#include <cmath>

static bool hasField(const sensor_msgs::msg::PointCloud2 & msg,
                     const std::string & field_name)
{
    for (const auto & field : msg.fields) {
        if (field.name == field_name) {
            return true;
        }
    }
    return false;
}

PointCloud parsePointCloud2(const sensor_msgs::msg::PointCloud2 & msg)
{
    PointCloud cloud;

    if (!hasField(msg, "x") || !hasField(msg, "y") || !hasField(msg, "z")) {
        return cloud;
    }

    const bool has_intensity = hasField(msg, "intensity");

    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");

    if (has_intensity) {
        sensor_msgs::PointCloud2ConstIterator<float> ii(msg, "intensity");
        for (; ix != ix.end(); ++ix, ++iy, ++iz, ++ii) {
            cloud.emplace_back(*ix, *iy, *iz, *ii);
        }
    } else {
        for (; ix != ix.end(); ++ix, ++iy, ++iz) {
            cloud.emplace_back(*ix, *iy, *iz, 0.0f);
        }
    }
    return cloud;
}

PointCloud filterByRange(const PointCloud & cloud, float min_range, float max_range)
{
    PointCloud filtered;
    filtered.reserve(cloud.size());
    for (const Eigen::Vector4f & pt : cloud) {
        float r = std::sqrt(pt.x()*pt.x() + pt.y()*pt.y() + pt.z()*pt.z());
        if (r >= min_range && r <= max_range) {
           filtered.push_back(pt);
        }
    }
    return filtered;
}

PointCloud filterByIntensity(const PointCloud & cloud, float min_intensity)
{
    PointCloud filtered;
    filtered.reserve(cloud.size());
    for (const auto & pt : cloud) {
        if (pt.w() >= min_intensity) {
            filtered.push_back(pt);
        }
    }
    return filtered;
}

PointCloud voxelDownSample(const PointCloud & cloud, float voxel_size)
{
    struct Accumulator {
        Eigen::Vector4f sum = Eigen::Vector4f::Zero();
        int count = 0;
    };

    // pack three ints into one 64-bit key
    auto make_key = [](int ix, int iy, int iz) -> int64_t {
        return (static_cast<int64_t>(ix) & 0x1FFFFF) << 42 |
               (static_cast<int64_t>(iy) & 0x1FFFFF) << 21 |
               (static_cast<int64_t>(iz) & 0x1FFFFF);
    };

    std::unordered_map<int64_t, Accumulator> voxels;
    voxels.reserve(cloud.size());

    for (const auto & pt : cloud) {
        int ix = static_cast<int>(std::floor(pt.x() / voxel_size));
        int iy = static_cast<int>(std::floor(pt.y() / voxel_size));
        int iz = static_cast<int>(std::floor(pt.z() / voxel_size));
        auto & acc = voxels[make_key(ix, iy, iz)];
        acc.sum   += pt;
        acc.count++;
    }

    PointCloud downsampled;
    downsampled.reserve(voxels.size());
    for (const auto & [key, acc] : voxels) {
        downsampled.push_back(acc.sum / static_cast<float>(acc.count));
    }
    return downsampled;
}

int getNumberOfNans(const PointCloud & cloud){
    int nan_count = 0;
    for (const auto & pt : cloud) {
        if (!std::isfinite(pt.head<3>().norm())) nan_count++;
    }
    return nan_count;
}

float maxRange(const sensor_msgs::msg::PointCloud2 & msg){
    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");
    
    float max_range;
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      float x = *ix;
      float y = *iy;
      float z = *iz;

      // Max range
      float r = std::sqrt(x*x + y*y + z*z);
      if (r > max_range) max_range = r;

    }
    return max_range;
}

float minRange(const sensor_msgs::msg::PointCloud2 & msg){
    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");
    
    float min_range = 0;
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      float x = *ix;
      float y = *iy;
      float z = *iz;

      // Max range
      float r = std::sqrt(x*x + y*y + z*z);
      if (r < min_range) min_range = r;

    }
    return min_range;
}

bool isNewKeyframe(const Eigen::Isometry3d& current_pose,
                    const Eigen::Isometry3d& last_kf_pose,
                    double trans_threshold,
                    double rot_threshold_deg,
                    bool icp_converged,
                    int icp_num_correspondences,
                    double icp_mean_residual,
                    int min_keyframe_correspondences,
                    double max_keyframe_residual,
                    int frames_since_last_keyframe, 
                    int max_frames_threshold,
                    int cloud_id)       
{
    double trans = (current_pose.translation() - last_kf_pose.translation()).norm();
    Eigen::Matrix3d R = current_pose.linear() * last_kf_pose.linear().transpose();
    double rot = Eigen::AngleAxisd(R).angle() * 180.0 / M_PI;

    bool translation_ok = trans > trans_threshold;
    bool rotation_ok    = rot > rot_threshold_deg;
    bool forced_by_time = frames_since_last_keyframe >= max_frames_threshold;
    bool min_interval_ok = frames_since_last_keyframe > 0.5 * max_frames_threshold;

    // Adaptive residual threshold: strict when fresh, lenient when old
    float age_ratio = std::min(1.0f, static_cast<float>(frames_since_last_keyframe) / max_frames_threshold);
    float max_allowed_residual = max_keyframe_residual * age_ratio;

    bool quality_good = icp_converged 
                     && icp_num_correspondences > min_keyframe_correspondences
                     && icp_mean_residual < max_allowed_residual;

    bool keyframe = ((translation_ok || rotation_ok) && min_interval_ok && quality_good) 
                 || (forced_by_time && icp_converged && icp_mean_residual < max_allowed_residual);

    if (keyframe) {
        // ---- open fresh CSV on first keyframe call in this program run ----
        static bool initialized = false;
        static std::ofstream file;

        if (!initialized) {
            file.open("kf_metrics.csv", std::ios::out | std::ios::trunc);
            if (file.is_open()) {
                file << "cloud_id,trans,rot_deg,trans_threshold,rot_threshold_deg,icp_converged,icp_corr,icp_mean_residual,min_corr,max_residual,frames_elapsed,forced_by_time,age_ratio,max_allowed_residual,quality_good\n";
                file.flush();
            } else {
                std::cerr << "Warning: Could not open CSV file: kf_metrics.csv\n";
            }
            initialized = true;
        }

        if (file.is_open()) {
            std::ostringstream oss;
            oss << cloud_id << "," << trans << "," << rot << "," << trans_threshold << "," << rot_threshold_deg
                << "," << icp_converged << "," << icp_num_correspondences << "," << icp_mean_residual
                << "," << min_keyframe_correspondences << "," << max_keyframe_residual
                << "," << frames_since_last_keyframe << "," << forced_by_time
                << "," << age_ratio << "," << max_allowed_residual << "," << quality_good << "\n";
            file << oss.str();
            file.flush();
        }
    }

    return keyframe;
}