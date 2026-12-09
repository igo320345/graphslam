#include <graphslam/graph_builder.hpp>
#include <graphslam/graph_optimizer.hpp>

#include <cmath>
#include <stdexcept>

int main() {
    graphslam::GraphBuilder builder;
    builder.addOdometryMeasurement({1, 2, 3.1}, Eigen::Matrix3d::Identity());
    builder.addOdometryMeasurement({1, -0.5, 0.4}, Eigen::Matrix3d::Identity());

    const auto& truth = builder.poseGraph();
    graphslam::PoseGraph graph = truth;
    graphslam::GraphOptimizer optimizer;
    if (optimizer.optimize(graph) > 1e-20) throw std::runtime_error("exact chain");

    graph.setPose(1, {0.6, 2.4, -3.0});
    graph.setPose(2, {0.1, 1.7, -2.0});
    if (optimizer.computeError(graph) < 0.1) throw std::runtime_error("initial error");
    if (optimizer.optimize(graph) > 1e-14) throw std::runtime_error("final error");
    
    for (int id = 0; id < 3; ++id)
        if (!truth.nodes()[id].toMatrix().isApprox(graph.nodes()[id].toMatrix(), 1e-7))
            throw std::runtime_error("pose recovery");

    graphslam::PoseGraph weighted;
    weighted.addNode({2, 3, 0});
    weighted.addNode({});
    weighted.addEdge(0, 1, {1, 0, 0}, Eigen::Matrix3d::Identity());
    weighted.addEdge(0, 1, {3, 0, 0}, 3 * Eigen::Matrix3d::Identity());
    if (std::abs(optimizer.optimize(weighted) - 3) > 1e-10 ||
        std::abs(weighted.nodes()[1].x() - 4.5) > 1e-10)
        throw std::runtime_error("weighted least squares");
}
