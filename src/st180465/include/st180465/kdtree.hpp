#pragma once
#include "st180465/point_cloud_utils.hpp"
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <vector>

// ------------------------------------------------------------------
// KDTree
// ------------------------------------------------------------------
struct KDNode {
    Eigen::Vector3f normal;   // smallest eigenvector → surface normal
    Eigen::Vector3f mean;     // μ of this node's points
    Eigen::Vector3f split_dir; 
    float split_val;          // projection of μ onto split direction
    int left  = -1;           // index into nodes_ array, -1 = leaf
    int right = -1;
    std::vector<int> indices; // non-empty only at leaves
};

class KDTree {
public:
    void build(const PointCloud & cloud, int min_leaf_size);
    // returns index of nearest neighbour in cloud, and its normal
    int nearestNeighbour(const Eigen::Vector3f & query,
                         float & dist_sq) const;
    size_t nodeCount() const { return nodes_.size(); }
    int nearestNeighbourWithNormal(const Eigen::Vector3f & query,
                                float & dist_sq,
                                Eigen::Vector3f & normal) const;
private:
    int buildRecursive(std::vector<int> & indices, int depth);
    std::vector<KDNode> nodes_;
    const PointCloud * cloud_ = nullptr;
    int min_leaf_size_ = 10;
};