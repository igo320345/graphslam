#pragma once

#include <array>
#include <vector>

#include "pose2d.hpp"

namespace graphslam {
    class Edge {
        public:
            Edge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d& information);
            int fromId() const { return fromId_; }
            int toId() const { return toId_; }
            const Pose2D& measurement() const { return measurement_; }
            const Eigen::Matrix3d& information() const { return information_; }
            Pose2D relativePose(const std::vector<Pose2D>& nodes) const;
            Eigen::Vector3d residual(const Pose2D& predicted) const;
            std::array<Eigen::Matrix3d, 2> jacobians(const Pose2D& predicted, double fromTheta) const;
        private:
            int fromId_;
            int toId_;
            Pose2D measurement_;
            Eigen::Matrix3d information_;
    };
}
