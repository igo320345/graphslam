#include <graphslam/graph_builder.hpp>

namespace graphslam {

    GraphBuilder::GraphBuilder() {
        currentPoseId_ = poseGraph_.addNode(Pose2D()); // start with (0, 0, 0) pose
    } 

    void GraphBuilder::addOdometryMeasurement(const Pose2D& odometry,
                                            const Eigen::Matrix3d& uncertainty) {
    
        Pose2D newPose = predictNewPose(odometry);
        int newPoseId = poseGraph_.addNode(newPose);

        const Eigen::Matrix3d information = uncertainty.inverse();
        poseGraph_.addEdge(currentPoseId_, newPoseId, odometry, information);
        currentPoseId_ = newPoseId;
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
