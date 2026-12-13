#pragma once

#include "pose_graph.hpp"
#include "icp.hpp"

namespace graphslam {
    class GraphBuilder {
        public:
            GraphBuilder();
            bool addMeasurement(const Pose2D& odometry, const LaserScan& scan, const ICP& icp);
            const PoseGraph& poseGraph() const { return poseGraph_; }
            int currentPoseId() const { return currentPoseId_; }
        private:
            Pose2D predictNewPose(const Pose2D& odometry) const;
            LaserScan previousScan_;
            Pose2D previousOdometry_;
            PoseGraph poseGraph_;
            int currentPoseId_;
    };
}