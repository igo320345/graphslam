#include <graphslam/graph_builder.hpp>

namespace graphslam {

    GraphBuilder::GraphBuilder() {
        currentPoseId_ = poseGraph_.addNode(Pose2D()); // start with (0, 0, 0) pose
    } 

    bool GraphBuilder::addMeasurement(const Pose2D& odometry, const LaserScan& scan, const ICP& icp) {
        if (scan.points.size() < 3) return false;
        if (previousScan_.points.empty()) {
            previousScan_ = scan;
            previousOdometry_ = odometry;
            return true;
        }
        if (scan.timestamp <= previousScan_.timestamp) return false;

        const Eigen::Matrix3d relative = previousOdometry_.inverse().toMatrix() * odometry.toMatrix();
        const Pose2D delta(relative(0, 2), relative(1, 2), std::atan2(relative(1, 0), relative(0, 0)));
        const auto result = icp.align(scan, previousScan_, delta);
        if (!result.converged || !result.transformation.toMatrix().allFinite() ||
            !result.information.allFinite()) return false;

        const int nextId = poseGraph_.addNode(predictNewPose(delta));
        poseGraph_.addEdge(currentPoseId_, nextId, result.transformation, result.information);
        currentPoseId_ = nextId;
        previousOdometry_ = odometry;
        previousScan_ = scan;
        return true;
    }

    Pose2D GraphBuilder::predictNewPose(const Pose2D& odometry) const {
        const Pose2D& pose = poseGraph_.nodes().at(currentPoseId_);
        const double c = std::cos(pose.theta());
        const double s = std::sin(pose.theta());
        return Pose2D(pose.x() + c * odometry.x() - s * odometry.y(),
                    pose.y() + s * odometry.x() + c * odometry.y(),
                    pose.theta() + odometry.theta());
    }
}
