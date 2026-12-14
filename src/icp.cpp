#include <graphslam/icp.hpp>

#include <graphslam/utils.hpp>

#include <Eigen/SVD>
#include <Eigen/Cholesky>
#include <cmath>
#include <map>
#include <utility>

namespace graphslam {
    LaserScan ICP::preprocess(const LaserScan& scan) const {
        LaserScan filtered;
        filtered.timestamp = scan.timestamp;
        if (!std::isfinite(filter_.minRange) || filter_.minRange < 0 ||
            !(filter_.maxRange >= filter_.minRange) || !filter_.sensorOrigin.allFinite() ||
            !std::isfinite(filter_.voxelSize) || filter_.voxelSize < 0) return filtered;

        struct Cell {
            std::size_t index;
            std::size_t count = 0;
        };

        std::map<std::pair<double, double>, Cell> cells;
        filtered.points.reserve(scan.points.size());
        for (const auto& point : scan.points) {
            if (!point.allFinite()) continue;
            const double range = (point - filter_.sensorOrigin).norm();
            if (range < filter_.minRange || range > filter_.maxRange) continue;
            if (filter_.voxelSize == 0) {
                filtered.points.push_back(point);
                continue;
            }

            const auto key = std::make_pair(std::floor(point.x() / filter_.voxelSize),
                                            std::floor(point.y() / filter_.voxelSize));
            auto [it, inserted] = cells.try_emplace(key, Cell{filtered.points.size()});
            if (inserted) filtered.points.push_back(Eigen::Vector2d::Zero());
            auto& cell = it->second;
            auto& centroid = filtered.points[cell.index];
            ++cell.count;
            centroid += (point - centroid) / cell.count;
        }
        return filtered;
    }

    ICPResult ICP::align(const LaserScan& currentScan, const LaserScan& previousScan,
                         const Pose2D& initialGuess) const {
        constexpr double rotationTolerance = 1e-5;
        constexpr double translationTolerance = 1e-4;
        constexpr double minOverlap = 0.25;
        constexpr std::size_t minMatches = 3;

        if (!std::isfinite(maxDistance_) || maxDistance_ <= 0 || maxIterations_ <= 0) return {};
        if (!std::isfinite(pointStdDev_) || pointStdDev_ <= 0) return {};
        const LaserScan current = preprocess(currentScan);
        const LaserScan previous = preprocess(previousScan);
        if (previous.points.size() < minMatches || current.points.size() < minMatches ||
            !initialGuess.toMatrix().allFinite()) return {};

        double angle = initialGuess.theta();
        Eigen::Vector2d translation(initialGuess.x(), initialGuess.y());
        Eigen::Matrix2d rotation = Eigen::Rotation2Dd(angle).toRotationMatrix();
        std::vector<Match> matches;
        matches.reserve(current.points.size());

        for (int iter = 0; iter < maxIterations_; ++iter) {
            findMatches(current, previous, rotation, translation, matches);
            const double overlap = (double) matches.size() / current.points.size();
            if (matches.size() < minMatches || overlap < minOverlap) return {};

            const double previousAngle = angle;
            const Eigen::Vector2d previousTranslation = translation;
            if (!bestFit(matches, rotation, translation)) return {};
            angle = std::atan2(rotation(1, 0), rotation(0, 0));

            const double rotationChange = std::abs(wrap(angle - previousAngle));
            const double translationChange = (translation - previousTranslation).norm();
            const bool converged = rotationChange < rotationTolerance &&
                                   translationChange < translationTolerance;
            if (!converged) continue;

            ICPResult result;
            if (!estimateCovariance(matches, previous.points.size(), rotation, translation, result))
                return {};

            result.transformation = {translation.x(), translation.y(), angle};
            result.overlap = overlap;
            result.converged = true;
            return result;
        }
        return {};
    }

    void ICP::findMatches(const LaserScan& current, const LaserScan& previous,
                          const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                          std::vector<Match>& matches) const {
        const double maxDistanceSquared = maxDistance_ * maxDistance_;
        matches.clear();
        for (const auto& source : current.points) {
            const Eigen::Vector2d predicted = rotation * source + translation;
            double bestDistanceSquared = maxDistanceSquared;
            std::size_t nearest = previous.points.size();
            for (std::size_t j = 0; j < previous.points.size(); ++j) {
                const double distanceSquared = (predicted - previous.points[j]).squaredNorm();
                if (distanceSquared < bestDistanceSquared) {
                    bestDistanceSquared = distanceSquared;
                    nearest = j;
                }
            }
            if (nearest < previous.points.size())
                matches.push_back({source, previous.points[nearest], nearest});
        }
    }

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

        Eigen::Matrix2d crossCovariance = Eigen::Matrix2d::Zero();
        for (const auto& match : matches)
            crossCovariance += (match.source - sourceMean) * (match.target - targetMean).transpose();

        Eigen::JacobiSVD<Eigen::Matrix2d> svd(crossCovariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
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

    // Censi (2007): differentiate the optimum of 1/2 sum ||R p + t - q||^2 with respect to the original scan coordinates, holding matches fixed
    bool ICP::estimateCovariance(const std::vector<Match>& matches, std::size_t targetCount,
                                 const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                                 ICPResult& result) const {
        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        Eigen::Matrix3d B = Eigen::Matrix3d::Zero();
        std::vector<Eigen::Matrix<double, 3, 2>> targetDerivatives(targetCount, Eigen::Matrix<double, 3, 2>::Zero());
        double squaredError = 0;

        for (const auto& match : matches) {
            const Eigen::Vector2d p = rotation * match.source;
            const Eigen::Vector2d error = p + translation - match.target;
            squaredError += error.squaredNorm();
            Eigen::Matrix<double, 3, 2> Jt;
            Jt << 1, 0,
                  0, 1,
                  -p.y(), p.x();
            H += Jt * Jt.transpose();
            H(2, 2) -= p.dot(error);

            Eigen::Matrix<double, 3, 2> sourceDerivative = Jt * rotation;
            sourceDerivative.row(2) += Eigen::RowVector2d(error.y(), -error.x()) * rotation;
            B += sourceDerivative * sourceDerivative.transpose();
            targetDerivatives[match.targetIndex] -= Jt;
        }

        for (const auto& derivative : targetDerivatives)
            B += derivative * derivative.transpose();

        const Eigen::LLT<Eigen::Matrix3d> hessian(H);
        if (hessian.info() != Eigen::Success) return false;
        const Eigen::Matrix3d inverseH = hessian.solve(Eigen::Matrix3d::Identity());
        const double pointVariance = pointStdDev_ * pointStdDev_;
        result.covariance = pointVariance * inverseH * B * inverseH.transpose();
        if (!result.covariance.allFinite()) return false;
        const Eigen::LLT<Eigen::Matrix3d> covariance(result.covariance);
        if (covariance.info() != Eigen::Success) return false;
        result.information = covariance.solve(Eigen::Matrix3d::Identity());
        result.rmse = std::sqrt(squaredError / matches.size());
        return result.information.allFinite() && std::isfinite(result.rmse);
    }
}
