#include "st180465/lidar_odometry.hpp"
#include "st180465/kdtree.hpp"
#include <iostream>
#include <numeric>
#include <chrono>

// ---- Step 1: computeTreeAndNormals --------------------------------
// Build KDTree using maximum-spread split (PCA at each node).
// Leaf normals = smallest eigenvector of Σ at that leaf.
KDTree LidarOdometry::computeTreeAndNormals(const PointCloud & cloud)
{
    KDTree result;
    result.build(cloud, min_leaf_size_);
    return result;
}


// ---- Step 3: registerScan ----------------------------------------
Eigen::Isometry3d LidarOdometry::registerScan(const PointCloud & cloud)
{
    if (!initialized_) {
        auto t_start = std::chrono::steady_clock::now();
        auto tree = computeTreeAndNormals(cloud);
        auto t_end = std::chrono::steady_clock::now();

        double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
        std::cout << "[KDTree] Built with " << tree.nodeCount()
                << " nodes for cloud of " << cloud.size() << " pts in "
                << ms << " ms\n";
        prev_cloud_   = cloud;
        prev_tree_    = std::move(tree);
        initialized_  = true;
        return pose_;
    }

    Eigen::Isometry3d delta = icpPointToPlane(
        cloud, prev_cloud_, prev_tree_);

    pose_ = pose_ * delta;

    auto t_start = std::chrono::steady_clock::now();
    auto tree = computeTreeAndNormals(cloud);
    auto t_end = std::chrono::steady_clock::now();

    double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();
    std::cout << "[KDTree] Built with " << tree.nodeCount()
            << " nodes for cloud of " << cloud.size() << " pts in "
            << ms << " ms\n";
    prev_cloud_   = cloud;
    prev_tree_    = std::move(tree);

    return pose_;
}

// ---- Step 4: icpPointToPlane -------------------------------------
// To be implemented after KDTree is working
    // for max_iterations:
    //   1. for each source point: nearestNeighbour() in target_tree
    //   2. reject correspondences (distance/angle threshold)
    //   3. build 6x6 linear system (point-to-plane)
    //   4. solve with Eigen::LDLT → 6-DOF update [t, r]
    //   5. apply update, check convergence

Eigen::Isometry3d LidarOdometry::icpPointToPlane(
    const PointCloud & source,
    const PointCloud & target,
    const KDTree & target_tree)   // normals come from tree leaves
{
    const int    max_iterations     = 20;
    const float  max_dist_sq        = 1.0f * 1.0f;   // 1 m
    const float  max_normal_angle   = 45.0f * M_PI / 180.0f;
    const double convergence_thresh = 1e-6;

    // accumulated transform (starts at identity each call)
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    auto t_start = std::chrono::steady_clock::now();
    for (int iter = 0; iter < max_iterations; ++iter) {
        // 6x6 system: A * x = b,  x = [t, r] (translation first)
        Eigen::Matrix<double, 6, 6> A = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        int num_correspondences = 0;

        for (const auto & raw_pt : source) {
            // --- apply current estimate to source point ---
            Eigen::Vector3d pt_d  = raw_pt.head<3>().cast<double>();
            Eigen::Vector3d pt_transformed = T * pt_d;
            Eigen::Vector3f pt_f  = pt_transformed.cast<float>();

            // --- nearest neighbour in target tree ---
            float dist_sq;
            int nn_idx = target_tree.nearestNeighbour(pt_f, dist_sq);
            if (nn_idx < 0) continue;

            // --- distance rejection ---
            if (dist_sq > max_dist_sq) continue;

            // --- get normal from the leaf node that answered the query ---
            // We re-query to get the node; simpler: expose normal via a
            // second nearestNeighbour overload that also returns normal.
            // For now retrieve it via a helper (see note below).
            Eigen::Vector3f normal_f;
            target_tree.nearestNeighbourWithNormal(pt_f, dist_sq, normal_f);
            Eigen::Vector3d n = normal_f.cast<double>();

            // --- normal angle rejection ---
            // source point's approximate normal: use same tree on source side
            // (simpler: just reject if normal faces away from query direction)
            Eigen::Vector3d diff = (target[nn_idx].head<3>().cast<double>() - pt_transformed);
            if (std::abs(diff.normalized().dot(n)) < std::cos(max_normal_angle)) continue;

            // --- point-to-plane error: e = n^T (p_s - p_t) ---
            Eigen::Vector3d p_t = target[nn_idx].head<3>().cast<double>();
            double residual = n.dot(pt_transformed - p_t);

            // --- build row of the linear system ---
            // Jacobian of point-to-plane wrt [tx, ty, tz, rx, ry, rz]:
            // J = [n^T,  (pt_transformed × n)^T]
            Eigen::Vector3d cross = pt_transformed.cross(n);
            Eigen::Matrix<double, 6, 1> J;
            J << n, cross;

            A += J * J.transpose();
            b -= J * residual;
            num_correspondences++;
        }

        if (num_correspondences < 6) {
            std::cout << "[ICP] iter " << iter
                      << ": too few correspondences (" << num_correspondences << ")\n";
            break;
        }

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
        double update_norm = x.norm();
        std::cout << "[ICP] iter " << iter
                  << "  corr=" << num_correspondences
                  << "  |dx|=" << update_norm 
                  << "  took " << ms << " ms\n";
        if (update_norm < convergence_thresh) break;
    }

    return T;
}