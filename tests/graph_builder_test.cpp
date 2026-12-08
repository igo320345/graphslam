#include <graphslam/graph_builder.hpp>

#include <cmath>
#include <stdexcept>

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

int main() {
    graphslam::GraphBuilder builder;
    const auto& graph = builder.poseGraph();
    check(graph.nodes().size() == 1 && graph.edges().empty() && builder.currentPoseId() == 0,
          "initial graph");
    check(graph.nodes().front().toMatrix().isIdentity(), "origin");

    Eigen::Matrix3d covariance;
    covariance << 2, 0.5, 0, 0.5, 3, 0, 0, 0, 4;
    const graphslam::Pose2D first(1.25, -0.75, std::acos(-1.0) / 2);
    const graphslam::Pose2D second(2, 3, -0.25);
    Eigen::Matrix3d expected = Eigen::Matrix3d::Identity();
    int id = 0;
    for (const auto& motion : {first, second}) {
        builder.addOdometryMeasurement(motion, covariance);
        expected = expected * motion.toMatrix();
        ++id;
        check(builder.currentPoseId() == id && graph.nodes().size() == id + 1u &&
              graph.edges().size() == static_cast<unsigned>(id), "graph growth");
        check(graph.nodes().back().toMatrix().isApprox(expected), "pose composition");
        const auto& edge = graph.edges().back();
        check(edge.fromId() == id - 1 && edge.toId() == id, "edge endpoints");
        check(edge.measurement().toMatrix().isApprox(motion.toMatrix()), "relative measurement");
        check((edge.information() * covariance).isIdentity(), "edge information");
    }
    check((second.inverse().toMatrix() * second.toMatrix()).isIdentity(), "pose inverse");
}
