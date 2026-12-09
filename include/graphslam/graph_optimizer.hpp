#pragma once

#include "pose_graph.hpp"

namespace graphslam {
    class GraphOptimizer {
        public:
            double computeError(const Pose2D& predicted, const Pose2D& measured, const Eigen::Matrix3d& information) const;
            double computeError(const PoseGraph& graph) const;
            double optimize(PoseGraph& graph, int maxIterations = 20, double errorTolerance = 1e-8) const;
    };
}
