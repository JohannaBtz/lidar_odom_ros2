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

// ---- Logging helpers -----------------------------------------------
void LidarOdometry::initializeLogging(const std::string & log_file_path)
{
    log_file_.open(log_file_path, std::ios::app);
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


// ---- Step 3: registerScan ----------------------------------------
RegistrationResult LidarOdometry::registerScan(const PointCloud & cloud)
{
    nr_point_clouds_++;
    RegistrationResult result;

    if (!initialized_) {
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

    Eigen::Isometry3d guess = last_keyframe_pose_.inverse() * current_pose_;
    ICPResult icp_res = icpPointToPlane(cloud, keyframe_cloud_, keyframe_tree_, guess);

    //current_pose_ = icp_res.transform * current_pose_;
    current_pose_ = last_keyframe_pose_ * icp_res.transform;
    //current_pose_ = icp_res.transform * current_pose_; 
    result.pose = current_pose_;

    if (isNewKeyframe(current_pose_, last_keyframe_pose_,
                      cfg_.keyframe_translation_threshold,
                      cfg_.keyframe_rotation_threshold_deg,
                      icp_res.converged,
                      icp_res.num_correspondences,
                      icp_res.mean_residual,
                      cfg_.min_keyframe_correspondences,
                      cfg_.max_keyframe_residual,
                      frames_since_last_keyframe_,
                      max_frames_threshold_)) {
        result.new_keyframe = true;
        keyframes_++;
        frames_since_last_keyframe_ = 0;

         {
            std::ostringstream oss;
            oss << "[Register Scan] New keyframe detected. " << keyframes_ << "/" << nr_point_clouds_ << " are keyframes.\n";
            log(oss.str());
        }

        keyframe_cloud_ = cloud;

        auto t_start = std::chrono::steady_clock::now();
        keyframe_tree_ = computeTreeAndNormals(keyframe_cloud_);
        auto t_end = std::chrono::steady_clock::now();

        double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
        {
            std::ostringstream oss;
            oss << "[KDTree] Built with " << keyframe_tree_.nodeCount()
                    << " nodes for cloud of " << cloud.size() << " pts in "
                    << ms << " ms\n";
            log(oss.str());
        }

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
    const PointCloud & source,
    const PointCloud & target,
    const KDTree & target_tree,
    const Eigen::Isometry3d & initial_guess)   
{
    const float  max_normal_angle   = cfg_.icp_normal_angle_threshold_deg;
    const double convergence_thresh = 1e-6;

    // accumulated transform (starts at identity each call)
    Eigen::Isometry3d T = initial_guess;
    int last_num_correspondences = 0;
    double last_mean_residual = 0.0;
    bool converged = false;
    
    for (int iter = 0; iter < cfg_.icp_max_iterations; ++iter) {
        auto t_start = std::chrono::steady_clock::now();
        // 6x6 system: A * x = b,  x = [t, r] (translation first)
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        int num_correspondences = 0;
        int num_rej_correspondences = 0;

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
                if (dist_sq > cfg_.icp_max_correspondence_dist *
                                            cfg_.icp_max_correspondence_dist) continue;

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
            log("[ICP] no valid correspondences found\n");
            break;
        }

        std::vector<double> abs_residuals;
        abs_residuals.reserve(corrs.size());
        for (const auto& c : corrs) abs_residuals.push_back(std::abs(c.residual));
        std::nth_element(abs_residuals.begin(),
                        abs_residuals.begin() + abs_residuals.size()/2,
                        abs_residuals.end());
        double median = abs_residuals[abs_residuals.size()/2];
        double threshold = cfg_.icp_outlier_dist_threshold * std::max(median, 0.01); // your 2.0 multiplier

        // --- Pass 2: build linear system, rejecting outliers ---
        const int n = static_cast<int>(corrs.size());
        std::vector<Eigen::Matrix<double,6,6>> tA(n_threads, Eigen::Matrix<double,6,6>::Zero());
        std::vector<Eigen::Matrix<double,6,1>> tb(n_threads, Eigen::Matrix<double,6,1>::Zero());
        std::vector<int> t_rej(n_threads, 0); // <-- per-thread rejection counter

        #pragma omp parallel for schedule(static)
        for (int i = 0; i < n; ++i) {
            const int tid = omp_get_thread_num();
            // if (std::abs(corrs[i].residual) > threshold) {
            //     t_rej[tid]++;  // <-- no race, each thread writes its own slot
            //     continue;
            // }
            tA[tid].noalias() += corrs[i].J * corrs[i].J.transpose();
            tb[tid].noalias() -= corrs[i].J * corrs[i].residual;
        }

        // Reduction
        for (int t = 0; t < n_threads; ++t) {
            A += tA[t];
            b += tb[t];
            //num_rej_correspondences += t_rej[t]; // <-- accumulate here, sequentially
        }

        int valid_for_solve = num_correspondences - num_rej_correspondences;
        if (valid_for_solve < 6) {
            std::ostringstream oss;
            oss << "[ICP] iter " << iter
                      << ": too few correspondences (" << num_correspondences << ")\n";
            log(oss.str());
            break;
        }

        // compute mean absolute residual over accepted correspondences
        double sum_abs = 0.0;
        int accepted = 0;
        for (const auto &c : corrs) {
            if (std::abs(c.residual) <= threshold) {
                sum_abs += std::abs(c.residual);
                ++accepted;
            }
        }
        if (accepted > 0) last_mean_residual = sum_abs / accepted;
        last_num_correspondences = num_correspondences - num_rej_correspondences;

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

        {
            std::ostringstream oss;
            oss << "[ICP] iter " << iter
                      << "  corr = " << num_correspondences
                      << "  rej corr = " << num_rej_correspondences
                      << "  |dt|=" << t_norm
                      << "  |dr|=" << r_norm << "rad"
                      << "  mean res = " << last_mean_residual
                      << "  took " << ms << " ms\n";
            log(oss.str());
        }
        
        if (t_norm < cfg_.icp_convergence_translation &&
            r_norm < cfg_.icp_convergence_rotation) {
            converged = true;
            break;
        }
    }

    ICPResult res;
    res.transform = T;
    res.num_correspondences = last_num_correspondences;
    res.mean_residual = last_mean_residual;
    res.converged = converged;
    return res;
}