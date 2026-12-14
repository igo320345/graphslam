#include <graphslam/pose_graph.hpp>
#include <utility>

namespace graphslam {
    int PoseGraph::addNode(const Pose2D& pose, LaserScan scan) {
        int nodeId = nodes_.size();
        nodes_.push_back(pose);
        scans_.push_back(std::move(scan));
        return nodeId;
    }

    void PoseGraph::addEdge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d& information, EdgeType type) {
        edges_.emplace_back(fromId, toId, measurement, information, type);
    }
}
