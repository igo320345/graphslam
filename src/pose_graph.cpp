#include <graphslam/pose_graph.hpp>

namespace graphslam {
    PoseGraph::PoseGraph() {
        nodes_ = std::vector<Pose2D>();
        edges_ = std::vector<Edge>();
        covs_ = std::unordered_map<int, Eigen::Matrix3d>();

    }

    int PoseGraph::addNode(const Pose2D& pose) {
        int nodeId = nodes_.size();
        nodes_.push_back(pose);
        covs_[nodeId] = Eigen::Matrix3d::Identity();

        return nodeId;
    }

    int PoseGraph::addNode(const Pose2D& pose, const Eigen::Matrix3d& cov) {
        int nodeId = nodes_.size();
        nodes_.push_back(pose);
        covs_[nodeId] = cov;

        return nodeId;
    }

    void PoseGraph::addEdge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d& information) {
        edges_.emplace_back(fromId, toId, measurement, information);
    }
}