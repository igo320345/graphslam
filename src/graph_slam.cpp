#include <graphslam/graph_slam.hpp>

namespace graphslam {
    GraphSLAM::GraphSLAM(const ICP& icp, const LoopClosure& detector,
                         OptimizerConfig config)
        : icp_(icp), detector_(detector), optimizer_(config) {}

    bool GraphSLAM::processMeasurement(const Pose2D& odometry, const LaserScan& scan) {
        update_.reset();
        if (!builder_.addMeasurement(odometry, scan, icp_)) return false;

        prediction_ = graph().nodes().back();
        if (builder_.currentPoseId() == 0) return true;

        if (detector_.detectLoopClosure(builder_.poseGraph(), icp_)) {
            const double before = optimizer_.computeError(graph());
            const double after = optimizer_.optimize(builder_.poseGraph());
            update_ = OptimizationUpdate{before, after};
        }
        return true;
    }
}
