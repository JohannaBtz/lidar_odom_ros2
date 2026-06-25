#pragma once
#include "st180465/point_cloud_utils.hpp"
#include "st180465/kdtree.hpp"
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <vector>
#include <fstream>
#include <random>
#include <algorithm>

// ------------------------------------------------------------------
// LidarOdometry
// ------------------------------------------------------------------

struct LidarOdometryConfig {
    int    min_leaf_size                  = 14;
    // Normal estimation
    int    normal_k_neighbors             = 10;
    // ICP
    int    icp_max_iterations             = 20;
    double icp_max_correspondence_dist       = 2.0;
    double icp_convergence_translation       = 1.0e-4;
    double icp_convergence_rotation          = 1.0e-5;
    double icp_normal_angle_threshold_deg    = 45.0;
    double icp_outlier_dist_threshold        = 2.0;
    double keyframe_translation_threshold    = 0.5;   // meters
    double keyframe_rotation_threshold_deg   = 5.0;   // degrees
    double icp_max_correspondence_points     = 6000;

    // Keyframe quality thresholds
    int    min_keyframe_correspondences      = 20;
    double max_keyframe_residual             = 0.5;
    int    max_frames_threshold              = 30;
    float  icp_outlier_mad_multiplier        = 3.0;

    // map
    float  map_voxel_size                    = 0.15;   // meters
    float  map_local_radius                  = 40.0;   // meters
};

struct RegistrationResult {
    Eigen::Isometry3d pose;
    bool new_keyframe = false;
};

struct ICPResult {
    Eigen::Isometry3d transform;
    int num_correspondences;
    int num_rejected_correspondences = 0;
    int iterations = 0;
    double mean_residual;
    bool converged;
};

// ------------------------------------------------------------------
// Scan to Map
// ------------------------------------------------------------------

struct VoxelKey {
    int32_t x, y, z;
    bool operator==(const VoxelKey& o) const { return x==o.x && y==o.y && z==o.z; }
};
struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& k) const noexcept {
        return static_cast<std::size_t>(
            (static_cast<int64_t>(k.x) * 73856093) ^
            (static_cast<int64_t>(k.y) * 19349663) ^
            (static_cast<int64_t>(k.z) * 83492791));   // Teschner et al. spatial hash
    }
};
struct VoxelAccumulator { Eigen::Vector3f sum = Eigen::Vector3f::Zero(); int count = 0; };

class LidarOdometry {
public:
    explicit LidarOdometry(const LidarOdometryConfig & cfg = {})
    : cfg_(cfg),
      current_pose_(Eigen::Isometry3d::Identity()),
      initialized_(false)
    {}

    void initializeLogging(const std::string & log_file_path);
    RegistrationResult registerScan(const PointCloud & cloud);
    Eigen::Isometry3d getPose() const { return current_pose_; }

private:
    KDTree            computeTreeAndNormals(const PointCloud & cloud);
    ICPResult         icpPointToPlane(const PointCloud & source,
                                      const PointCloud & target,
                                      const KDTree     & target_tree,
                                      const Eigen::Isometry3d & initial_guess = Eigen::Isometry3d::Identity());
    void mergeIntoMap(const PointCloud & scan, const Eigen::Isometry3d & pose);
    void pruneMap(const Eigen::Vector3d & center);
    void rebuildMapTree();
                                      
    PointCloud local_map_cloud_;
    KDTree     local_map_tree_;
    std::unordered_map<VoxelKey, VoxelAccumulator, VoxelKeyHash> map_voxels_;

    void              log(const std::string & message);

    LidarOdometryConfig cfg_;
    Eigen::Isometry3d   last_keyframe_pose_;
    Eigen::Isometry3d   current_pose_;
    PointCloud          keyframe_cloud_;
    KDTree              keyframe_tree_;
    bool                initialized_ = false;
    int                 keyframes_ = 0;
    int                 nr_point_clouds_ = 0;
    std::ofstream       log_file_;
    int                 frames_since_last_keyframe_ = 0;
    std::mt19937 rng_{12345};
};

