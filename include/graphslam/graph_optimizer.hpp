#pragma once

#include <Eigen/SparseCore>
#include <vector>

#include "pose_graph.hpp"

namespace graphslam {
    class GraphOptimizer {
        public:
            double computeError(const PoseGraph& graph) const;
            double optimize(PoseGraph& graph, int maxIterations = 20, double errorTolerance = 1e-8) const;
            void buildSparseSystem(const PoseGraph& graph, Eigen::SparseMatrix<double>& H,
                                          Eigen::VectorXd& b, std::vector<Eigen::Triplet<double>>& entries) const;
            void updatePoses(PoseGraph& graph, const Eigen::VectorXd& dx) const;            
    };
}
