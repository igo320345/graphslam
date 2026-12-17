#pragma once

#include <Eigen/SparseCore>
#include <vector>

#include "pose_graph.hpp"

namespace graphslam {
    struct OptimizerConfig {
        double sequentialHuberDelta = 5.0;
        double loopClosureHuberDelta = 2.795;
        int maxIterations = 20;
        double errorTolerance = 1e-8;
    };

    class GraphOptimizer {
        public:
            GraphOptimizer(OptimizerConfig config = {}) : config_(config) {}

            double huberLoss(double r, double delta) const;
            double huberWeight(double r, double delta) const;
            double computeError(const PoseGraph& graph) const;
            double optimize(PoseGraph& graph) const;
            std::vector<Eigen::Matrix3d> computeMarginalCovariances(const PoseGraph& graph) const;
            void buildSparseSystem(const PoseGraph& graph, Eigen::SparseMatrix<double>& H,
                                   Eigen::VectorXd& b, std::vector<Eigen::Triplet<double>>& entries) const;
            void updatePoses(PoseGraph& graph, const Eigen::VectorXd& dx) const;

        private:
            double huberDelta(const Edge& edge) const;
            OptimizerConfig config_;
    };
}
