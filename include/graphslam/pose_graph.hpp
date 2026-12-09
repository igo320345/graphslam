#pragma once

#include <vector>
#include <unordered_map>
#include <Eigen/Geometry>

#include "pose2d.hpp"

namespace graphslam {
    class Edge {
        public:
            Edge(int fromId, int toId, Pose2D measurement, Eigen::Matrix3d information);
            int fromId() const { return fromId_; }
            int toId() const { return toId_; }
            const Pose2D& measurement() const { return measurement_; }
            const Eigen::Matrix3d& information() const { return information_; }
        private:
            int fromId_;
            int toId_;
            Pose2D measurement_;
            Eigen::Matrix3d information_;
    };

    class PoseGraph {
        public:
            PoseGraph();
            int addNode(const Pose2D& pose);
            int addNode(const Pose2D& pose, const Eigen::Matrix3d cov);
            void setPose(int id, const Pose2D& pose) { nodes_.at(id) = pose; }
            void addEdge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d information);
            const std::vector<Pose2D>& nodes() const { return nodes_; }
            const std::vector<Edge>& edges() const { return edges_; }
            const std::unordered_map<int, Eigen::Matrix3d>& covariances() const { return covs_; }
        private:
            std::vector<Pose2D> nodes_;
            std::vector<Edge> edges_;
            std::unordered_map<int, Eigen::Matrix3d> covs_;            
    };
}