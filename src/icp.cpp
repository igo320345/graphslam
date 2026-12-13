#include <graphslam/icp.hpp>

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

namespace graphslam {
    bool ICP::bestFit(const std::vector<Match>& matches, Eigen::Matrix2d& rotation,
                      Eigen::Vector2d& translation) const {
        Eigen::Vector2d sourceMean = Eigen::Vector2d::Zero();
        Eigen::Vector2d targetMean = Eigen::Vector2d::Zero();
        for (const auto& match : matches) {
            sourceMean += match.source;
            targetMean += match.target;
        }
        sourceMean /= matches.size();
        targetMean /= matches.size();

        Eigen::Matrix2d H = Eigen::Matrix2d::Zero();
        for (const auto& match : matches)
            H += (match.source - sourceMean) * (match.target - targetMean).transpose();

        Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        if (svd.info() != Eigen::Success || svd.singularValues()[0] < 1e-10) return false;

        const auto& U = svd.matrixU();
        Eigen::Matrix2d V = svd.matrixV();

        if ((V * U.transpose()).determinant() < 0) {
            if (svd.singularValues()[0] - svd.singularValues()[1] < 1e-10) return false;
            V.col(1) *= -1;
        }
        rotation = V * U.transpose();
        translation = targetMean - rotation * sourceMean;
        return true;
    }

    ICPResult ICP::align(const LaserScan& current, const LaserScan& previous,
                         const Pose2D& initialGuess) const {
        if (!std::isfinite(maxDistance_) || maxDistance_ <= 0 || maxIterations_ <= 0) return {};
        const double maxDistanceSquared = maxDistance_ * maxDistance_;
        if (previous.points.size() < 3 || current.points.size() < 3 ||
            !initialGuess.toMatrix().allFinite()) return {};

        double angle = initialGuess.theta();
        Eigen::Vector2d translation(initialGuess.x(), initialGuess.y());
        Eigen::Matrix2d rotation = Eigen::Rotation2Dd(angle).toRotationMatrix();
        std::vector<Match> matches;
        matches.reserve(current.points.size());

        for (int iter = 0; iter < maxIterations_; ++iter) {
            matches.clear();
            for (const auto& source : current.points) {
                const Eigen::Vector2d predicted = rotation * source + translation;
                double bestDistanceSquared = maxDistanceSquared;
                const Eigen::Vector2d* nearest = nullptr;
                for (const auto& target : previous.points) {
                    const double distanceSquared = (predicted - target).squaredNorm();
                    if (distanceSquared < bestDistanceSquared) {
                        bestDistanceSquared = distanceSquared;
                        nearest = &target;
                    }
                }
                if (nearest) matches.push_back({source, *nearest});
            }
            if (matches.size() < 3 || matches.size() * 4 < current.points.size()) return {};

            const Eigen::Vector2d oldTranslation = translation;
            if (!bestFit(matches, rotation, translation)) return {};
            const double newAngle = std::atan2(rotation(1, 0), rotation(0, 0));
            const double turn = std::remainder(newAngle - angle, 2 * std::acos(-1.0));
            angle = newAngle;
            if (std::abs(turn) >= 1e-5 || (translation - oldTranslation).norm() >= 1e-4) continue;

            double squaredError = 0;
            Eigen::Matrix3d information = Eigen::Matrix3d::Zero();
            for (const auto& match : matches) {
                const Eigen::Vector2d p = rotation * match.source;
                squaredError += (p + translation - match.target).squaredNorm();
                Eigen::Matrix<double, 2, 3> J;
                J << 1, 0, -p.y(),
                     0, 1,  p.x();
                information += J.transpose() * J;
            }
            const double mse = squaredError / matches.size();
            information /= mse;
            return {{translation.x(), translation.y(), angle}, information, std::sqrt(mse), true};
        }
        return {};
    }
}
