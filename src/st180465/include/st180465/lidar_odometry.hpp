#pragma once
#include "st180465/point_cloud_utils.hpp"
#include "st180465/kdtree.hpp"
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <vector>



// ------------------------------------------------------------------
// LidarOdometry
// ------------------------------------------------------------------

class LidarOdometry {
public:
    LidarOdometry(int min_leaf_size)
    : min_leaf_size_(min_leaf_size),
      pose_(Eigen::Isometry3d::Identity()),
      initialized_(false)
    {}
    Eigen::Isometry3d registerScan(const PointCloud & cloud);
    Eigen::Isometry3d getPose() const { return pose_; }

private:
    KDTree computeTreeAndNormals(const PointCloud & cloud);
    Eigen::Isometry3d icpPointToPlane(const PointCloud & source,
                                      const PointCloud & target,
                                      const KDTree & target_tree);

    Eigen::Isometry3d pose_;
    PointCloud prev_cloud_;
    Normals prev_normals_;
    KDTree prev_tree_;
    bool initialized_ = false;
    int min_leaf_size_ = 10;
};