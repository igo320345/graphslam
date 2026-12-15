#include <graphslam/icp.hpp>

#include <graphslam/utils.hpp>

#include <Eigen/Eigenvalues>
#include <array>
#include <algorithm>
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

    std::vector<ICP::SurfacePoint> ICP::estimateNormals(const LaserScan& scan) const {
        constexpr double radius = 0.4;
        constexpr double maxCurvature = 0.1;
        std::vector<SurfacePoint> target;
        target.reserve(scan.points.size());

        for (const auto& point : scan.points) {
            // Keep the seven closest samples, including the point itself.
            std::array<const Eigen::Vector2d*, 7> neighbors;
            std::array<double, 7> distances;
            distances.fill(radius * radius);
            std::size_t count = 0;
            for (const auto& sample : scan.points) {
                const double distance = (sample - point).squaredNorm();
                if (distance >= distances.back()) continue;
                std::size_t j = std::min(count, neighbors.size() - 1);
                while (j > 0 && distance < distances[j - 1]) {
                    distances[j] = distances[j - 1];
                    neighbors[j] = neighbors[j - 1];
                    --j;
                }
                distances[j] = distance;
                neighbors[j] = &sample;
                if (count < neighbors.size()) ++count;
            }
            if (count < 3) continue;

            Eigen::Vector2d mean = Eigen::Vector2d::Zero();
            for (std::size_t j = 0; j < count; ++j) mean += *neighbors[j];
            mean /= count;
            Eigen::Matrix2d scatter = Eigen::Matrix2d::Zero();
            for (std::size_t j = 0; j < count; ++j) {
                const Eigen::Vector2d offset = *neighbors[j] - mean;
                scatter += offset * offset.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> pca(scatter);
            if (pca.info() != Eigen::Success || scatter.trace() < 1e-10) continue;
            if (pca.eigenvalues()[0] > maxCurvature * scatter.trace()) continue;
            target.push_back({point, pca.eigenvectors().col(0)});
        }
        return target;
    }

    ICPResult ICP::align(const LaserScan& currentScan, const LaserScan& previousScan,
                         const Pose2D& initialGuess) const {
        constexpr double rotationTolerance = 1e-4;
        constexpr double translationTolerance = 5e-4;
        constexpr double minOverlap = 0.25;
        constexpr std::size_t minMatches = 3;

        if (!std::isfinite(maxDistance_) || maxDistance_ <= 0 || maxIterations_ <= 0) return {};
        if (!std::isfinite(pointStdDev_) || pointStdDev_ <= 0) return {};
        const LaserScan current = preprocess(currentScan);
        const auto target = estimateNormals(preprocess(previousScan));
        if (target.size() < minMatches || current.points.size() < minMatches ||
            !initialGuess.toMatrix().allFinite()) return {};

        double angle = initialGuess.theta();
        Eigen::Vector2d translation(initialGuess.x(), initialGuess.y());
        Eigen::Matrix2d rotation = Eigen::Rotation2Dd(angle).toRotationMatrix();
        std::vector<Match> matches;
        matches.reserve(current.points.size());

        for (int iter = 0; iter < maxIterations_; ++iter) {
            findMatches(current, target, rotation, translation, matches);
            const double overlap = (double) matches.size() / current.points.size();
            if (matches.size() < minMatches || overlap < minOverlap) return {};

            const double previousAngle = angle;
            Eigen::Vector3d step;
            if (!pointToLineStep(matches, target, rotation, translation, step)) return {};
            translation += step.head<2>();
            angle = wrap(angle + step.z());
            rotation = Eigen::Rotation2Dd(angle).toRotationMatrix();
            if (step.head<2>().norm() >= translationTolerance || std::abs(step.z()) >= rotationTolerance)
                continue;

            findMatches(current, target, rotation, translation, matches);
            if (matches.size() < minMatches || matches.size() < minOverlap * current.points.size()) return {};
            ICPResult result;
            if (!estimateCovariance(matches, target, rotation, translation, result))
                return {};

            result.transformation = {translation.x(), translation.y(), angle};
            result.overlap = static_cast<double>(matches.size()) / current.points.size();
            result.converged = true;
            return result;
        }
        return {};
    }

    void ICP::findMatches(const LaserScan& current, const std::vector<SurfacePoint>& target,
                          const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                          std::vector<Match>& matches) const {
        const double maxDistanceSquared = maxDistance_ * maxDistance_;
        matches.clear();
        for (const auto& source : current.points) {
            const Eigen::Vector2d predicted = rotation * source + translation;
            double bestDistanceSquared = maxDistanceSquared;
            std::size_t nearest = target.size();
            for (std::size_t j = 0; j < target.size(); ++j) {
                const double distanceSquared = (predicted - target[j].point).squaredNorm();
                if (distanceSquared < bestDistanceSquared) {
                    bestDistanceSquared = distanceSquared;
                    nearest = j;
                }
            }
            if (nearest < target.size())
                matches.push_back({source, nearest});
        }
    }

    // Derivative of n^T (R source + t - target) for additive x, y, yaw updates.
    static Eigen::Vector3d lineJacobian(const Eigen::Vector2d& p, const Eigen::Vector2d& n) {
        return {n.x(), n.y(), n.y() * p.x() - n.x() * p.y()};
    }

    bool ICP::pointToLineStep(const std::vector<Match>& matches, const std::vector<SurfacePoint>& target,
                              const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                              Eigen::Vector3d& step) const {
        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        Eigen::Vector3d b = Eigen::Vector3d::Zero();
        for (const auto& match : matches) {
            const auto& [q, normal] = target[match.targetIndex];
            const Eigen::Vector2d p = rotation * match.source;
            const double error = normal.dot(p + translation - q);
            const auto J = lineJacobian(p, normal);
            H += J * J.transpose();
            b += J * error;
        }

        if (H(2, 2) <= 0) return false;
        const double yawScale = std::sqrt(matches.size() / H(2, 2));
        const Eigen::DiagonalMatrix<double, 3> scale(1, 1, yawScale);
        const Eigen::LLT<Eigen::Matrix3d> solver(scale * H * scale);
        if (solver.info() != Eigen::Success || solver.rcond() < 1e-8) return false;
        step = scale * solver.solve(scale * (-b));
        return step.allFinite();
    }

    // Censi covariance conditional on fixed correspondences and target normals.
    bool ICP::estimateCovariance(const std::vector<Match>& matches, const std::vector<SurfacePoint>& target,
                                 const Eigen::Matrix2d& rotation, const Eigen::Vector2d& translation,
                                 ICPResult& result) const {
        using Mixed = Eigen::Matrix<double, 3, 2>;
        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        Eigen::Matrix3d B = Eigen::Matrix3d::Zero();
        std::vector<Mixed> targetDerivatives(target.size(), Mixed::Zero());
        double squaredError = 0;

        for (const auto& match : matches) {
            const auto& [q, normal] = target[match.targetIndex];
            const Eigen::Vector2d p = rotation * match.source;
            const double error = normal.dot(p + translation - q);
            const auto J = lineJacobian(p, normal);
            squaredError += error * error;
            H += J * J.transpose();
            H(2, 2) -= error * normal.dot(p);

            const Mixed projected = J * normal.transpose();
            Mixed sourceDerivative = projected * rotation;
            sourceDerivative.row(2) += error * Eigen::RowVector2d(normal.y(), -normal.x()) * rotation;
            B += sourceDerivative * sourceDerivative.transpose();
            targetDerivatives[match.targetIndex] -= projected;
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
