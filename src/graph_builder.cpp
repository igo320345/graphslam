#include <graphslam/graph_builder.hpp>
#include <graphslam/utils.hpp>

namespace graphslam {
    GraphBuilder::GraphBuilder() {
        poseGraph_.addNode(Pose2D()); // start with (0, 0, 0) pose
    }

    bool GraphBuilder::addMeasurement(const Pose2D& odometry, const LaserScan& scan, const ICP& icp) {
        if (!std::isfinite(scan.timestamp) || !odometry.toMatrix().allFinite()) return false;
        if (poseGraph_.scans().back().points.empty()) {
            if (icp.preprocess(scan).points.size() < 3) return false;
            poseGraph_.setScan(currentPoseId(), scan);
            previousOdometry_ = odometry;
            return true;
        }

        const auto& reference = poseGraph_.scans().back();
        if (scan.timestamp <= reference.timestamp) return false;
        const Pose2D delta = toPose(previousOdometry_.inverse().toMatrix() * odometry.toMatrix());
        const auto match = icp.align(scan, reference, delta);
        if (!match.converged || !match.transformation.toMatrix().allFinite() ||
            !match.information.allFinite()) return false;

        const int nextId = poseGraph_.addNode(predictNewPose(delta), scan);
        poseGraph_.addEdge(nextId - 1, nextId, match.transformation, match.information);
        previousOdometry_ = odometry;
        return true;
    }

    Pose2D GraphBuilder::predictNewPose(const Pose2D& odometry) const {
        const Pose2D& pose = poseGraph_.nodes().back();
        const double c = std::cos(pose.theta());
        const double s = std::sin(pose.theta());
        return Pose2D(pose.x() + c * odometry.x() - s * odometry.y(),
                      pose.y() + s * odometry.x() + c * odometry.y(),
                      pose.theta() + odometry.theta());
    }
}
