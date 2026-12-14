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
            GraphSLAM(int optimizationInterval = 10, const ICP& icp = ICP{},
                               const LoopClosure& detector = {}, OptimizerConfig config = {});

            bool processMeasurement(const Pose2D& odometry, const LaserScan& scan);
            std::optional<OptimizationUpdate> finish();

            const PoseGraph& graph() const { return builder_.poseGraph(); }
            const Pose2D& prediction() const { return prediction_; }
            const std::optional<OptimizationUpdate>& lastUpdate() const { return update_; }

        private:
            OptimizationUpdate optimize();

            GraphBuilder builder_;
            ICP icp_;
            LoopClosure detector_;
            GraphOptimizer optimizer_;
            Pose2D prediction_;
            int interval_;
            int pending_ = 0;
            std::optional<OptimizationUpdate> update_;
    };
}
