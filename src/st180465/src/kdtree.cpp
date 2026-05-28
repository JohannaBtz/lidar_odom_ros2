#include <iostream>
#include <numeric>
#include <chrono>
#include "st180465/kdtree.hpp"


// ---- Step 2: KDTree::build ----------------------------------------
// For each node:
//   1. Compute μ and Σ of points
//   2. Eigen-decompose Σ → largest eigenvector = split direction
//                        → smallest eigenvector = normal
//   3. Split points by signed distance to plane {μ, largest_eigenvec}
//   4. Recurse on left/right subsets
void KDTree::build(const PointCloud & cloud, int min_leaf_size)
{
    cloud_ = cloud;
    min_leaf_size_ = min_leaf_size;
    std::vector<int> indices(cloud.size());
    std::iota(indices.begin(), indices.end(), 0);
    buildRecursive(indices, 0);
}

int KDTree::buildRecursive(std::vector<int> & indices, int depth)
{
    // 1. compute μ = mean of points[indices]
    Eigen::Vector3f mu = Eigen::Vector3f::Zero();
    for (int idx : indices) {
        mu += (cloud_)[idx].head<3>();
    }
    mu /= static_cast<float>(indices.size());

    // 2. compute Σ = covariance matrix
    Eigen::Matrix3f sigma = Eigen::Matrix3f::Zero();
    for (int idx : indices) {
        Eigen::Vector3f d = (cloud_)[idx].head<3>() - mu;
        sigma += d * d.transpose();
    }
    sigma /= static_cast<float>(indices.size());

    // 3. SelfAdjointEigenSolver → eigenvalues/vectors
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(sigma);
    Eigen::Vector3f eigenvalues  = solver.eigenvalues();  
    Eigen::Matrix3f eigenvectors = solver.eigenvectors(); 

    // 4. split_dir = eigenvector of largest eigenvalue
    //    normal     = eigenvector of smallest eigenvalue
    Eigen::Vector3f normal     = eigenvectors.col(0);
    Eigen::Vector3f split_dir  = eigenvectors.col(2);

    // 5. partition indices by sign of (pt - μ).dot(split_dir)
    std::vector<int> left_indices, right_indices;
    for (int idx : indices) {
        float signed_dist = ((cloud_)[idx].head<3>() - mu).dot(split_dir);
        if (signed_dist > 0) {
            right_indices.push_back(idx);
        } else {
            left_indices.push_back(idx);
        }
    }

    // 6. if leaf (few points): store indices + normal, return
    if (left_indices.empty() || right_indices.empty() || indices.size() <= min_leaf_size_) {
        KDNode leaf;
        leaf.mean        = mu;
        leaf.normal      = normal;
        leaf.split_val   = 0.0f;
        leaf.indices     = indices; // store all points at this leaf
        leaf.left        = -1;
        leaf.right       = -1;
        nodes_.push_back(leaf);
        return nodes_.size() - 1;
    }
    // 7. else: recurse left/right
    else{
        KDNode node;
        node.mean       = mu;
        node.normal     = normal;
        node.split_dir  = split_dir;
        node.split_val  = mu.dot(split_dir);
        node.left       = buildRecursive(left_indices,  depth + 1);
        node.right      = buildRecursive(right_indices, depth + 1);
        // no indices stored at internal nodes
        nodes_.push_back(node);
        return nodes_.size() - 1;
    }
}


int KDTree::nearestNeighbourWithNormal(const Eigen::Vector3f & query,
                                        float & dist_sq,
                                        Eigen::Vector3f & normal) const
{
    // If the tree is empty, abort immediately
    if (nodes_.empty()) {
        dist_sq = std::numeric_limits<float>::max();
        normal = Eigen::Vector3f::Zero();
        return -1;
    }

    int best_idx = -1;
    dist_sq = std::numeric_limits<float>::max();
    normal = Eigen::Vector3f::Zero();

    // Threshold for normal validity (squared norm)
    // Adjust this value based on your PCA calculation scales
    const float min_normal_sq_norm = 1e-4f; 

    // Explicit execution stack to eliminate std::function overhead.
    // A depth of 64 accommodates trees with billions of nodes.
    int node_stack[64];
    int stack_ptr = 0;

    // Push the root node onto the stack (assuming last node is root)
    node_stack[stack_ptr++] = static_cast<int>(nodes_.size()) - 1;

    while (stack_ptr > 0) {
        if (stack_ptr >= 64) {
            std::cerr << "Critical: KD-Tree stack overflow detected! Depth exceeded 1024.\n";
            break;
        }
        int node_idx = node_stack[--stack_ptr];
        const KDNode & node = nodes_[node_idx];

        // --- Leaf Node Processing ---
        if (node.left == -1) {
            // Pruning Optimization: Check if the leaf normal has valid structure.
            // If the normal vector is too close to zero, this geometry is too degenerated
            // for high-quality point-to-plane matching. Skip this leaf entirely.
            if (node.normal.squaredNorm() < min_normal_sq_norm) {
                continue;
            }

            // Traditional distance check inside the leaf
            for (int idx : node.indices) {
                float d = ((cloud_)[idx].head<3>() - query).squaredNorm();
                if (d < dist_sq) {
                    dist_sq  = d;
                    best_idx = idx;
                    normal   = node.normal; 
                }
            }
            continue;
        }

        // --- Internal Node Processing ---
        float signed_dist = (query - node.mean).dot(node.split_dir);
        
        int near_child = (signed_dist <= 0) ? node.left : node.right;
        int far_child  = (signed_dist <= 0) ? node.right : node.left;

        // Bounding box pruning rule
        if (signed_dist * signed_dist < dist_sq) {
            // Push far child first so near child is popped and processed first
            node_stack[stack_ptr++] = far_child;
        }
        node_stack[stack_ptr++] = near_child;
    }

    return best_idx;
}

// ---- KDTree::nearestNeighbour ------------------------------------
int KDTree::nearestNeighbour(const Eigen::Vector3f & query,
                              float & dist_sq) const
{
    int best_idx = -1;
    dist_sq = std::numeric_limits<float>::max();

    // recursive lambda to traverse the tree
    std::function<void(int)> search = [&](int node_idx) {
        if (node_idx < 0 || node_idx >= (int)nodes_.size()) return;
        const KDNode & node = nodes_[node_idx];

        // --- leaf: check all points ---
        if (node.left == -1) {
            for (int idx : node.indices) {
                float d = ((cloud_)[idx].head<3>() - query).squaredNorm();
                if (d < dist_sq) {
                    dist_sq  = d;
                    best_idx = idx;
                }
            }
            return;
        }

        // --- internal node: choose near/far child ---
        float signed_dist = (query - node.mean).dot(node.split_dir);
        int near_child = (signed_dist <= 0) ? node.left : node.right;
        int far_child  = (signed_dist <= 0) ? node.right : node.left;

        // always search near side first
        search(near_child);

        // only search far side if it could contain a closer point
        if (signed_dist * signed_dist < dist_sq) {
            search(far_child);
        }
    };

    // root is the last node pushed
    search(nodes_.size() - 1);
    return best_idx;
}
