#pragma once

#include <vector>

#include "laser_scan.hpp"
#include "pose2d.hpp"

namespace graphslam {
    struct ICPResult {
        Pose2D transformation;
        Eigen::Matrix3d information = Eigen::Matrix3d::Identity();
        double rmse = 0;
        bool converged = false;
    };

    struct Match {
        Eigen::Vector2d source;
        Eigen::Vector2d target;
    };

    class ICP {
        public:
            explicit ICP(double maxDistance = 0.12, int maxIterations = 60)
                : maxDistance_(maxDistance), maxIterations_(maxIterations) {}

            ICPResult align(const LaserScan& current, const LaserScan& previous,
                            const Pose2D& initialGuess) const;

        private:
            bool bestFit(const std::vector<Match>& matches, Eigen::Matrix2d& rotation,
                                Eigen::Vector2d& translation) const;

            double maxDistance_;
            int maxIterations_;
    };
}
