#pragma once

#include <vector>

#include "pose2d.hpp"
#include "edge.hpp"
#include "laser_scan.hpp"

namespace graphslam {
    class PoseGraph {
        public:
            int addNode(const Pose2D& pose, LaserScan scan = {});
            void setScan(int id, const LaserScan& scan) { scans_.at(id) = scan; }
            void setPose(int id, const Pose2D& pose) { nodes_.at(id) = pose; }
            void addEdge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d& information,
                     EdgeType type = EdgeType::Sequential);
            const std::vector<Pose2D>& nodes() const { return nodes_; }
            const std::vector<LaserScan>& scans() const { return scans_; }
            const std::vector<Edge>& edges() const { return edges_; }
        private:
            std::vector<Pose2D> nodes_;
            std::vector<LaserScan> scans_;
            std::vector<Edge> edges_;
    };
}
