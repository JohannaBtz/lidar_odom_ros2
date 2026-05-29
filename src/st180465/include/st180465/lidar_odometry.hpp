#pragma once
#include "st180465/point_cloud_utils.hpp"
#include "st180465/kdtree.hpp"
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <vector>
#include <fstream>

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
    // Keyframe quality thresholds
    int    min_keyframe_correspondences      = 20;
    double max_keyframe_residual             = 0.5;
    int    max_frames_threshold              = 30;
    float  icp_outlier_mad_multiplier        = 3.0;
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
};