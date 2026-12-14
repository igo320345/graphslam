#pragma once

#include "pose_graph.hpp"
#include "icp.hpp"

namespace graphslam {
    class GraphBuilder {
        public:
            GraphBuilder();
            bool addMeasurement(const Pose2D& odometry, const LaserScan& scan, const ICP& icp);
            PoseGraph& poseGraph() { return poseGraph_; }
            const PoseGraph& poseGraph() const { return poseGraph_; }
            int currentPoseId() const { return static_cast<int>(poseGraph_.nodes().size()) - 1; }
        private:
            Pose2D predictNewPose(const Pose2D& odometry) const;
            Pose2D previousOdometry_;
            PoseGraph poseGraph_;
    };
}
