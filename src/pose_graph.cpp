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

    int PoseGraph::addNode(const Pose2D& pose, const Eigen::Matrix3d cov) {
        int nodeId = nodes_.size();
        nodes_.push_back(pose);
        covs_[nodeId] = cov;

        return nodeId;
    }

    void PoseGraph::addEdge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d information) {
        Edge edge = Edge(fromId, toId, measurement, information);
        edges_.push_back(edge);
    }

    Edge::Edge(int fromId, int toId, Pose2D measurement, Eigen::Matrix3d information) {
        fromId_ = fromId;
        toId_ = toId;
        measurement_ = measurement;
        information_ = information;
    }
}