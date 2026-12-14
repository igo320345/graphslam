#include <graphslam/utils.hpp>
#include <graphslam/graph_optimizer.hpp>

#include <Eigen/SparseCholesky>

namespace graphslam {
    namespace {
        void appendBlock(std::vector<Eigen::Triplet<double>>& entries, int row, int col, const Eigen::Matrix3d& block) {
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    entries.emplace_back(row + i, col + j, block(i, j));
        }
    }

    double GraphOptimizer::huberDelta(const Edge& edge) const {
        return edge.type() == EdgeType::LoopClosure
            ? config_.loopClosureHuberDelta : config_.sequentialHuberDelta;
    }

    double GraphOptimizer::huberLoss(double r, double delta) const {
        if (r <= delta) return 0.5 * r * r;
        return delta * (r - 0.5 * delta);
    }

    double GraphOptimizer::huberWeight(double r, double delta) const {
        if (r <= delta) return 1.0;
        return delta / r;
    }

    void GraphOptimizer::buildSparseSystem(const PoseGraph& graph, Eigen::SparseMatrix<double>& H,
                                           Eigen::VectorXd& b, std::vector<Eigen::Triplet<double>>& entries) const {
        const Eigen::Index size = graph.nodes().empty() ? 0 : 3 * (graph.nodes().size() - 1); // we exclude pose 0 from optimization to keep it fixed
        b.setZero(size);
        entries.clear();

        for (const Edge& edge : graph.edges()) {
            const auto predicted = edge.relativePose(graph.nodes());
            const auto error = edge.residual(predicted);
            const auto& omega = edge.information();
            const double r = std::sqrt(error.dot(omega * error));
            const double weight = huberWeight(r, huberDelta(edge));
            const Eigen::Matrix3d information = weight * omega;
            const auto [Aij, Bij] = edge.jacobians(predicted, graph.nodes()[edge.fromId()].theta());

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

    void GraphOptimizer::updatePoses(PoseGraph& graph, const Eigen::VectorXd& dx) const {
        for (size_t id = 1; id < graph.nodes().size(); ++id) {
            const auto& pose = graph.nodes()[id];
            const auto delta = dx.segment<3>(3 * (id - 1));
            graph.setPose(id, Pose2D(pose.x() + delta.x(), pose.y() + delta.y(),
                                     wrap(pose.theta() + delta.z())));
        }
    }

    double GraphOptimizer::computeError(const PoseGraph& graph) const {
        double cost = 0;
        for (const Edge& edge : graph.edges()) {
            const Eigen::Vector3d residual = edge.residual(edge.relativePose(graph.nodes()));
            const double r = std::sqrt(residual.dot(edge.information() * residual));
            cost += huberLoss(r, huberDelta(edge));
        }
        return cost;
    }

    double GraphOptimizer::optimize(PoseGraph& graph) const {
        double cost = computeError(graph);
        if (!std::isfinite(cost) || !std::isfinite(config_.errorTolerance) || config_.errorTolerance < 0) return cost;

        if (config_.maxIterations <= 0 || graph.nodes().size() < 2) return cost;
        Eigen::SparseMatrix<double> H;
        Eigen::VectorXd b, dx;
        Eigen::SimplicialLLT<Eigen::SparseMatrix<double>> solver;
        std::vector<Eigen::Triplet<double>> entries;
        entries.reserve(36 * graph.edges().size()); // up to four 3x3 blocks per edge

        for (int iter = 0; iter < config_.maxIterations; ++iter) {
            buildSparseSystem(graph, H, b, entries);
            if (iter == 0) solver.analyzePattern(H);
            solver.factorize(H);
            if (solver.info() != Eigen::Success) break;
            dx = solver.solve(-b);
            if (!dx.allFinite()) break;

            updatePoses(graph, dx);
            const double previousCost = cost;
            cost = computeError(graph);
            if (std::abs(previousCost - cost) <= config_.errorTolerance) break;
        }
        return cost;
    }
}
