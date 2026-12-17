#pragma once

#include <optional>
#include "graph_builder.hpp"
#include "graph_optimizer.hpp"
#include "loop_closure.hpp"

namespace graphslam {
    struct OptimizationUpdate {
        double before;
        double after;
    };

    class GraphSLAM {
        public:
            explicit GraphSLAM(const ICP& icp = ICP{}, const LoopClosure& detector = {},
                               OptimizerConfig config = {});

            bool processMeasurement(const Pose2D& odometry, const LaserScan& scan);

            const PoseGraph& graph() const { return builder_.poseGraph(); }
            std::vector<Eigen::Matrix3d> computeMarginalCovariances() const {
                return optimizer_.computeMarginalCovariances(graph());
            }
            const Pose2D& prediction() const { return prediction_; }
            const std::optional<OptimizationUpdate>& lastUpdate() const { return update_; }

        private:
            GraphBuilder builder_;
            ICP icp_;
            LoopClosure detector_;
            GraphOptimizer optimizer_;
            Pose2D prediction_;
            std::optional<OptimizationUpdate> update_;
    };
}
