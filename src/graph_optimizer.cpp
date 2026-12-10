#include <graphslam/graph_optimizer.hpp>

#include <Eigen/SparseCholesky>

namespace graphslam {
    namespace {
        double wrap(double angle) {
            return std::atan2(std::sin(angle), std::cos(angle));
        }

        Pose2D relativePose(const Pose2D& from, const Pose2D& to) {
            const Eigen::Vector2d delta(to.x() - from.x(), to.y() - from.y());
            const Eigen::Vector2d local = Eigen::Rotation2Dd(-from.theta()) * delta;

            return Pose2D(local.x(), local.y(), to.theta() - from.theta());
        }

        Eigen::Vector3d residual(const Pose2D& predicted, const Pose2D& measured) {
            return {predicted.x() - measured.x(), predicted.y() - measured.y(),
                    wrap(predicted.theta() - measured.theta())};
        }

        void appendBlock(std::vector<Eigen::Triplet<double>>& entries, int row, int col, const Eigen::Matrix3d& block) {
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    entries.emplace_back(row + i, col + j, block(i, j));
        }

        void buildSparseSystem(const PoseGraph& graph, Eigen::SparseMatrix<double>& H, Eigen::VectorXd& b) {
            const Eigen::Index size = 3 * (graph.nodes().size() - 1); // we exclude pose 0 from optimization to keep it fixed
            b.setZero(size);
            std::vector<Eigen::Triplet<double>> entries;

            for (const Edge& edge : graph.edges()) {
                const auto& from = graph.nodes().at(edge.fromId());
                const auto predicted = relativePose(from, graph.nodes().at(edge.toId()));
                const auto error = residual(predicted, edge.measurement());
                const auto& information = edge.information();
                const double c = std::cos(from.theta()), s = std::sin(from.theta());
                Eigen::Matrix3d Aij, Bij;
                Aij << -c, -s, predicted.y(), s, -c, -predicted.x(), 0, 0, -1;
                Bij << c, s, 0, -s, c, 0, 0, 0, 1;

                const int i = 3 * (edge.fromId() - 1);
                const int j = 3 * (edge.toId() - 1);
                if (i >= 0) {
                    appendBlock(entries, i, i, Aij.transpose() * information * Aij);
                    b.segment<3>(i) += Aij.transpose() * information * error;
                }
                if (j >= 0) {
                    appendBlock(entries, j, j, Bij.transpose() * information * Bij);
                    b.segment<3>(j) += Bij.transpose() * information * error;
                }
                if (i >= 0 && j >= 0) {
                    const Eigen::Matrix3d cross = Aij.transpose() * information * Bij;
                    appendBlock(entries, i, j, cross);
                    appendBlock(entries, j, i, cross.transpose());
                }
            }

            H.resize(size, size);
            H.setFromTriplets(entries.begin(), entries.end());
        }

        void updatePoses(PoseGraph& graph, const Eigen::VectorXd& dx) {
            for (int id = 1; id < static_cast<int>(graph.nodes().size()); ++id) {
                const auto& pose = graph.nodes()[id];
                const auto delta = dx.segment<3>(3 * (id - 1));
                graph.setPose(id, Pose2D(pose.x() + delta.x(), pose.y() + delta.y(),
                                         wrap(pose.theta() + delta.z())));
            }
        }
    }

    double GraphOptimizer::computeError(const Pose2D& predicted, const Pose2D& measured,
                                        const Eigen::Matrix3d& information) const {
        const auto error = residual(predicted, measured);
        return error.dot(information * error);
    }

    double GraphOptimizer::computeError(const PoseGraph& graph) const {
        double cost = 0;
        for (const Edge& edge : graph.edges()) {
            const auto predicted = relativePose(graph.nodes().at(edge.fromId()),
                                                graph.nodes().at(edge.toId()));
            cost += computeError(predicted, edge.measurement(), edge.information());
        }
        return cost;
    }

    double GraphOptimizer::optimize(PoseGraph& graph, int maxIterations, double errorTolerance) const {
        double cost = computeError(graph);
        if (!std::isfinite(cost) || !std::isfinite(errorTolerance) || errorTolerance < 0) return cost;

        for (int iter = 0; iter < maxIterations && graph.nodes().size() > 1; ++iter) {
            Eigen::SparseMatrix<double> H;
            Eigen::VectorXd b;
            buildSparseSystem(graph, H, b);

            Eigen::SimplicialLLT<Eigen::SparseMatrix<double>> solver(H);
            if (solver.info() != Eigen::Success) break;
            const Eigen::VectorXd dx = solver.solve(-b);
            if (!dx.allFinite()) break;

            updatePoses(graph, dx);
            const double previousCost = cost;
            cost = computeError(graph);
            if (std::abs(previousCost - cost) <= errorTolerance) break;
        }
        return cost;
    }
}
