#include <graphslam/graph_slam.hpp>

#include <algorithm>

namespace graphslam {
    GraphSLAM::GraphSLAM(int optimizationInterval, const ICP& icp, const LoopClosure& detector,
                         OptimizerConfig config)
        : icp_(icp), detector_(detector), optimizer_(config), interval_(std::max(1, optimizationInterval)) {}

    bool GraphSLAM::processMeasurement(const Pose2D& odometry, const LaserScan& scan) {
        update_.reset();
        if (!builder_.addMeasurement(odometry, scan, icp_)) return false;

        prediction_ = graph().nodes().back();
        if (builder_.currentPoseId() == 0) return true;

        detector_.detectLoopClosure(builder_.poseGraph(), icp_);
        ++pending_;
        if (pending_ >= interval_) update_ = optimize();
        return true;
    }

    OptimizationUpdate GraphSLAM::optimize() {
        const double before = optimizer_.computeError(graph());
        const double after = optimizer_.optimize(builder_.poseGraph());
        pending_ = 0;
        return {before, after};
    }

    std::optional<OptimizationUpdate> GraphSLAM::finish() {
        update_.reset();
        if (pending_ > 0) update_ = optimize();
        return update_;
    }
}
