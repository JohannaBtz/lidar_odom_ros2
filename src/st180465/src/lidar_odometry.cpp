#include "st180465/lidar_odometry.hpp"
#include "st180465/kdtree.hpp"
#include <iostream>
#include <numeric>
#include <chrono>
#include <sstream>

struct Correspondence {
    Eigen::Matrix<double,6,1> J;
    double residual;
};

void LidarOdometry::initializeLogging(const std::string & log_file_path)
{
    log_file_.open(log_file_path, std::ios::out | std::ios::trunc);
    if (!log_file_.is_open()) {
        std::cerr << "Warning: Could not open log file: " << log_file_path << "\n";
    }
}

void LidarOdometry::log(const std::string & message)
{
    if (log_file_.is_open()) {
        log_file_ << message;
        log_file_.flush();
    }
}

// ---- Step 1: computeTreeAndNormals --------------------------------
// Build KDTree using maximum-spread split (PCA at each node).
// Leaf normals = smallest eigenvector of Σ at that leaf.
KDTree LidarOdometry::computeTreeAndNormals(const PointCloud & cloud)
{
    KDTree result;
    result.build(cloud, cfg_.min_leaf_size);
    return result;
}

static inline VoxelKey toVoxelKey(const Eigen::Vector3f & p, float voxel_size)
{
    return { static_cast<int32_t>(std::floor(p.x() / voxel_size)),
             static_cast<int32_t>(std::floor(p.y() / voxel_size)),
             static_cast<int32_t>(std::floor(p.z() / voxel_size)) };
}

// Explain 1
// 1. Map representation: An hash map from 3D grid cell → running point statistics, i.e. a sparse voxel grid.
// A map point only starts to exist once a point is present in that voxel.

// Points get transformed into world frame by the current pose estimate
// This means that map quality is coupled to odometry quality
// The voxel mean (sum/count) is what eventually becomes a point in local_map_cloud_, 
// which decouples map density from raw scan density.
void LidarOdometry::mergeIntoMap(const PointCloud & scan, const Eigen::Isometry3d & pose)
{
    for (const auto & raw_pt : scan) {
        Eigen::Vector3f p_f = (pose * raw_pt.head<3>().cast<double>()).cast<float>();
        auto & cell = map_voxels_[toVoxelKey(p_f, cfg_.map_voxel_size)];
        cell.sum   += p_f;
        cell.count += 1;
    }
}

void LidarOdometry::pruneMap(const Eigen::Vector3d & center)
{
    const float r2 = cfg_.map_local_radius * cfg_.map_local_radius;
    const Eigen::Vector3f c = center.cast<float>();
    std::size_t erased = 0;

    for (auto it = map_voxels_.begin(); it != map_voxels_.end(); ) {
        Eigen::Vector3f mean = it->second.sum / static_cast<float>(it->second.count);
        if ((mean - c).squaredNorm() > r2) { it = map_voxels_.erase(it); ++erased; }
        else ++it;
    }

    std::ostringstream oss;
    oss << "[Prune] erased " << erased << " / " << (map_voxels_.size() + erased) << " voxels\n";
    log(oss.str());
}


void LidarOdometry::rebuildMapTree()
{
    PointCloud flat;
    flat.reserve(map_voxels_.size());
    for (const auto & [key, cell] : map_voxels_) {
        Eigen::Vector3f mean = cell.sum / static_cast<float>(cell.count);
        flat.emplace_back(mean.x(), mean.y(), mean.z(), 0.0f);
    }
    local_map_cloud_ = std::move(flat);

    auto t_start = std::chrono::steady_clock::now();
    local_map_tree_ = computeTreeAndNormals(local_map_cloud_);
    auto t_end = std::chrono::steady_clock::now();

    double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    std::ostringstream oss;
    oss << "[Map] Rebuilt: " << local_map_tree_.nodeCount() << " nodes, "
        << local_map_cloud_.size() << " pts (" << map_voxels_.size() << " voxels) in "
        << ms << " ms\n";
    log(oss.str());
}


// ---- Step 3: registerScan ----------------------------------------
RegistrationResult LidarOdometry::registerScan(const PointCloud & cloud)
{
    nr_point_clouds_++;
    RegistrationResult result;

    if (!initialized_) {
        mergeIntoMap(cloud, current_pose_);
        rebuildMapTree();

        auto t_start = std::chrono::steady_clock::now();
        auto tree = computeTreeAndNormals(cloud);
        auto t_end = std::chrono::steady_clock::now();

        double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
        std::ostringstream oss;
        oss << "[KDTree] Built with " << tree.nodeCount()
                << " nodes for cloud of " << cloud.size() << " pts in "
                << ms << " ms\n";
        log(oss.str());

        keyframe_cloud_ = cloud;
        keyframe_tree_  = std::move(tree);
        initialized_    = true;
        result.pose     = current_pose_;
        result.new_keyframe = false;
        last_keyframe_pose_ = current_pose_;
        frames_since_last_keyframe_ = 0;
        return result;
    }

    // Explain 2:
    // After initialization,every subsequent scan is registered against the local_map.
    // There is no delta composition step, since ICP is solving directly in world frame against the world-frame map.
    Eigen::Isometry3d guess = current_pose_;   // map is in world frame already
    ICPResult icp_res = icpPointToPlane(cloud, local_map_cloud_, local_map_tree_, guess);
    current_pose_ = icp_res.transform;          // ICP result IS the world pose now

    result.pose = current_pose_;

    // Explain 3:
    // A scan only contributes to the map if ICP either fully converged or hit a "good enough" 

    const bool good_enough =
    icp_res.num_correspondences >= cfg_.min_keyframe_correspondences &&
    icp_res.mean_residual       <= cfg_.max_keyframe_residual;

    if (icp_res.converged || good_enough) {
        mergeIntoMap(cloud, current_pose_);
    }

    // Explain 4: Prune the map to maintain locality
    // Merging into the hash map is relatively cheap
    // Pruning + rebuilding the KDTree is not. Pruning requires calculating the mean of each voxel.
    // Rebuilding: full hash map traversal + mean recomputation + full KDTree construction + per-leaf PCA
    // I reused the isNewKeyframe() function to gate the expensive operations

    if (isNewKeyframe(current_pose_, last_keyframe_pose_,
                      cfg_.keyframe_translation_threshold,
                      cfg_.keyframe_rotation_threshold_deg,
                      icp_res.converged,
                      icp_res.num_correspondences,
                      icp_res.mean_residual,
                      cfg_.min_keyframe_correspondences,
                      cfg_.max_keyframe_residual,
                      frames_since_last_keyframe_,
                      cfg_.max_frames_threshold,
                      nr_point_clouds_)) {
        result.new_keyframe = true;
        keyframes_++;
        frames_since_last_keyframe_ = 0;

        {
            std::ostringstream oss;
            oss << "[Register Scan] New keyframe detected. " << keyframes_ << "/" << nr_point_clouds_ << " are keyframes.\n";
            log(oss.str());
        }

        pruneMap(current_pose_.translation());  // expensive ops only at keyframe cadence
        rebuildMapTree();

        last_keyframe_pose_ = current_pose_;

    } else {
        result.new_keyframe = false;
        frames_since_last_keyframe_++;
    }
    
    return result;
}

// ---- Step 4: icpPointToPlane -------------------------------------
    // for max_iterations:
    //   1. for each source point: nearestNeighbour() in target_tree
    //   2. reject correspondences (distance/angle threshold)
    //   3. build 6x6 linear system (point-to-plane)
    //   4. solve with Eigen::LDLT → 6-DOF update [t, r]
    //   5. apply update, check convergence

ICPResult LidarOdometry::icpPointToPlane(
    const PointCloud & source_full,
    const PointCloud & target,
    const KDTree & target_tree,
    const Eigen::Isometry3d & initial_guess)   
{
    const double convergence_thresh = 1e-6;

    const std::size_t kMaxSourcePoints = cfg_.icp_max_correspondence_points; 
    PointCloud source;
    if (source_full.size() > kMaxSourcePoints) {
        source.reserve(kMaxSourcePoints);
        std::sample(source_full.begin(), source_full.end(),
                    std::back_inserter(source), kMaxSourcePoints, rng_);
    } else {
        source = source_full;
    }

    // accumulated transform (starts at identity each call)
    Eigen::Isometry3d T = initial_guess;
    int last_num_correspondences = 0;
    int last_num_rejected_correspondences = 0;
    double last_mean_residual = 0.0;
    double last_t_norm = 0.0;
    double last_r_norm = 0.0;
    bool converged = false;
    int total_iterations = 0;

    auto t_total_start = std::chrono::steady_clock::now();
    for (int iter = 0; iter < cfg_.icp_max_iterations; ++iter) {
        auto t_start = std::chrono::steady_clock::now();
        // 6x6 system: A * x = b,  x = [t, r] (translation first)
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        int num_correspondences = 0;

        // store correspondences
        std::vector<Correspondence> corrs;
        corrs.reserve(source.size());

        // --- Pass 1: collect all valid correspondences and residuals ---
        const int n_threads = omp_get_max_threads();
        std::vector<std::vector<Correspondence>> thread_corrs(n_threads);
        
        
        #pragma omp parallel
        {
            const int tid = omp_get_thread_num();
            thread_corrs[tid].reserve(source.size() / n_threads + 1);

            #pragma omp for nowait schedule(static)
            for (int i = 0; i < static_cast<int>(source.size()); ++i) {
                const auto& raw_pt = source[i];

                Eigen::Vector3d pt_d         = raw_pt.head<3>().cast<double>();
                Eigen::Vector3d pt_transformed = T * pt_d;
                Eigen::Vector3f pt_f         = pt_transformed.cast<float>();

                float dist_sq;
                Eigen::Vector3f normal_f;
                
                int nn_idx = target_tree.nearestNeighbourWithNormal(pt_f, dist_sq, normal_f);
                if (nn_idx < 0 || nn_idx >= static_cast<int>(target.size())) {
                    continue;
                }
                if (dist_sq > cfg_.icp_max_correspondence_dist * cfg_.icp_max_correspondence_dist) {
                    continue;
                }

                Eigen::Vector3d n    = normal_f.cast<double>();
                Eigen::Vector3d p_t  = target[nn_idx].head<3>().cast<double>();
                double residual      = n.dot(pt_transformed - p_t);
                Eigen::Vector3d cross = pt_transformed.cross(n);
                

                Eigen::Matrix<double, 6, 1> J;
                J << n, cross;
                
                #pragma omp atomic
                num_correspondences++;

                thread_corrs[tid].push_back({J, residual});
            }
        }

        // Merge – single allocation, no lock contention
        for (auto& tc : thread_corrs)
            corrs.insert(corrs.end(),
                 std::make_move_iterator(tc.begin()),
                 std::make_move_iterator(tc.end()));

        // --- Compute median absolute residual ---
        if (corrs.empty()) {
            total_iterations = iter + 1;
            break;
        }

        std::vector<double> abs_residuals;
        abs_residuals.reserve(corrs.size());
        for (const auto& c : corrs) abs_residuals.push_back(std::abs(c.residual));
        // Median of absolute residuals
        std::nth_element(abs_residuals.begin(),
                        abs_residuals.begin() + abs_residuals.size()/2,
                        abs_residuals.end());
        double median_abs_residual = abs_residuals[abs_residuals.size()/2];


        // Median Absolute Deviation (MAD)
        std::vector<double> deviations;
        deviations.reserve(corrs.size());
        for (const auto& c : corrs) {
            deviations.push_back(std::abs(std::abs(c.residual) - median_abs_residual));
        }
        std::nth_element(deviations.begin(),
                        deviations.begin() + deviations.size()/2,
                        deviations.end());
        double mad = deviations[deviations.size()/2];


        // Threshold: median + k*MAD (k typically 2.5-3.0 for robust rejection)
        // Or simpler: k*MAD alone
        double k_mad = cfg_.icp_outlier_mad_multiplier; // e.g., 2.5
        double threshold = median_abs_residual + k_mad * std::max(mad, 1e-6);

        // --- Pass 2: consistent rejection ---
        int accepted = 0;
        for (const auto &c : corrs) {
            if (std::abs(c.residual) < threshold) {  // Strict 
                A.noalias() += c.J * c.J.transpose();
                b.noalias() -= c.J * c.residual;
                ++accepted;
            }
        }

        last_num_correspondences = num_correspondences;
        last_num_rejected_correspondences = num_correspondences - accepted;
        // Mean residual (same rejection criterion)
        double sum_abs = 0.0;
        for (const auto &c : corrs) {
            if (std::abs(c.residual) < threshold) {  // Must match
                sum_abs += std::abs(c.residual);
            }
        }
        if (accepted > 0) last_mean_residual = sum_abs / accepted;

        // --- solve 6x6 system ---
        Eigen::Matrix<double, 6, 1> x = A.ldlt().solve(b);

        // --- apply update ---
        Eigen::Vector3d t_upd = x.head<3>();
        Eigen::Vector3d r_upd = x.tail<3>();   // small-angle rotation vector

        Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
        delta.translation()     = t_upd;
        delta.linear()          = (Eigen::AngleAxisd(r_upd.norm(),
                                    r_upd.norm() > 1e-10 ? r_upd.normalized()
                                                         : Eigen::Vector3d::UnitX()))
                                   .toRotationMatrix();
        T = delta * T;

        auto t_end = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
        
        // --- convergence check ---
        double t_norm = t_upd.norm();  // metres
        double r_norm = r_upd.norm();  // radians
        last_t_norm = t_norm;
        last_r_norm = r_norm;
        total_iterations = iter + 1;

        if (t_norm < cfg_.icp_convergence_translation &&
            r_norm < cfg_.icp_convergence_rotation) {
            converged = true;
            break;
        }
    }

    auto t_total_end = std::chrono::steady_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(t_total_end - t_total_start).count();

    {
        std::ostringstream oss;
        oss << "[ICP] cloud " << nr_point_clouds_
            << " iter=" << total_iterations
            << " converged=" << converged
            << " corr=" << last_num_correspondences
            << " rej corr=" << last_num_rejected_correspondences
            << " |dt|=" << last_t_norm
            << " |dr|=" << last_r_norm << "rad"
            << " mean res=" << last_mean_residual
            << " took " << total_ms << " ms\n";
        log(oss.str());
    }

    ICPResult res;
    res.transform = T;
    res.num_correspondences = last_num_correspondences;
    res.num_rejected_correspondences = last_num_rejected_correspondences;
    res.iterations = total_iterations;
    res.mean_residual = last_mean_residual;
    res.converged = converged;
    return res;
}