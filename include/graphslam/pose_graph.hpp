#pragma once

#include <unordered_map>

#include "pose2d.hpp"
#include "edge.hpp"

namespace graphslam {
    class PoseGraph {
        public:
            PoseGraph();
            int addNode(const Pose2D& pose);
            int addNode(const Pose2D& pose, const Eigen::Matrix3d& cov);
            void setPose(int id, const Pose2D& pose) { nodes_.at(id) = pose; }
            void addEdge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d& information);
            const std::vector<Pose2D>& nodes() const { return nodes_; }
            const std::vector<Edge>& edges() const { return edges_; }
            const std::unordered_map<int, Eigen::Matrix3d>& covariances() const { return covs_; }
        private:
            std::vector<Pose2D> nodes_;
            std::vector<Edge> edges_;
            std::unordered_map<int, Eigen::Matrix3d> covs_;            
    };
}