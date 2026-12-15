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
        double overlap = 0;
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    };

    struct ScanFilter {
        double minRange = 0.25;
        double maxRange = 30.0;
        double voxelSize = 0.05;
        Eigen::Vector2d sensorOrigin = Eigen::Vector2d::Zero();
    };

    class ICP {
        public:
            explicit ICP(double maxDistance = 0.1, int maxIterations = 100, double pointStdDev = 0.02,
                         const ScanFilter& filter = {})
                : maxDistance_(maxDistance), maxIterations_(maxIterations),
                  pointStdDev_(pointStdDev), filter_(filter) {}

            LaserScan preprocess(const LaserScan& scan) const;

            ICPResult align(const LaserScan& current, const LaserScan& previous,
                            const Pose2D& initialGuess) const;

        private:
            struct SurfacePoint {
                Eigen::Vector2d point;
                Eigen::Vector2d normal;
            };

            struct Match {
                Eigen::Vector2d source;
                std::size_t targetIndex;
            };

            std::vector<SurfacePoint> estimateNormals(const LaserScan& scan) const;
            void findMatches(const LaserScan& current, const std::vector<SurfacePoint>& target,
                             const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                             std::vector<Match>& matches) const;
            bool pointToLineStep(const std::vector<Match>& matches, const std::vector<SurfacePoint>& target,
                                 const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                                 Eigen::Vector3d& step) const;
            bool estimateCovariance(const std::vector<Match>& matches, const std::vector<SurfacePoint>& target,
                                    const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                                    ICPResult& result) const;

            double maxDistance_;
            int maxIterations_;
            double pointStdDev_;
            ScanFilter filter_;
    };
}
