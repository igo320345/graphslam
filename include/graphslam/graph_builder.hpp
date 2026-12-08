#pragma once

#include <Eigen/Geometry>

#include "pose_graph.hpp"

namespace graphslam {
    class GraphBuilder {
        public:
            GraphBuilder();
            void addOdometryMeasurement(const Pose2D& odometry, const Eigen::Matrix3d& covariance);

            const PoseGraph& poseGraph() const { return poseGraph_; }
            int currentPoseId() const { return currentPoseId_; }
        private:
            Pose2D predictNewPose(const Pose2D& odometry) const;
            PoseGraph poseGraph_;
            int currentPoseId_;
    };
}