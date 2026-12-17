#include <graphslam/utils.hpp>
#include <graphslam/edge.hpp>

namespace graphslam {
    Edge::Edge(int fromId, int toId, const Pose2D& measurement, const Eigen::Matrix3d& information, EdgeType type)
        : type_(type), fromId_(fromId), toId_(toId), measurement_(measurement), information_(information) {}

    Pose2D Edge::relativePose(const std::vector<Pose2D>& nodes) const {
        const auto& from = nodes.at(fromId_);
        const auto& to = nodes.at(toId_);
        const Eigen::Vector2d delta(to.x() - from.x(), to.y() - from.y());
        const Eigen::Vector2d local = Eigen::Rotation2Dd(-from.theta()) * delta;

        return Pose2D(local.x(), local.y(), to.theta() - from.theta());
    }

    Eigen::Vector3d Edge::residual(const Pose2D& predicted) const {
        return {predicted.x() - measurement_.x(), predicted.y() - measurement_.y(),
                wrap(predicted.theta() - measurement_.theta())};
    }

    std::array<Eigen::Matrix3d, 2> Edge::jacobians(const Pose2D& predicted, double fromTheta) const {
        const double c = std::cos(fromTheta), s = std::sin(fromTheta);
        Eigen::Matrix3d Aij, Bij;
        Aij << -c, -s, predicted.y(), s, -c, -predicted.x(), 0, 0, -1;
        Bij << c, s, 0, -s, c, 0, 0, 0, 1;

        return {Aij, Bij};
    }
}
