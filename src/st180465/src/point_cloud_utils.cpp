#include "st180465/point_cloud_utils.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>



PointCloud parsePointCloud2(const sensor_msgs::msg::PointCloud2 & msg)
{
    PointCloud cloud;

    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");
    sensor_msgs::PointCloud2ConstIterator<float> ii(msg, "intensity");

    for (; ix != ix.end(); ++ix, ++iy, ++iz, ++ii) {
        cloud.emplace_back(*ix, *iy, *iz, *ii);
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
                   const Eigen::Isometry3d& last_kf_pose)
{
    double trans = (current_pose.translation() - last_kf_pose.translation()).norm();

    Eigen::Matrix3d R = current_pose.linear() * last_kf_pose.linear().transpose();
    double rot = Eigen::AngleAxisd(R).angle();

    return trans > 1.0 || rot > 0.2; // tune these
}