#include <graphslam/loop_closure.hpp>

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace graphslam {
    bool LoopClosure::detectLoopClosure(PoseGraph& graph, const ICP& icp) const {
        const auto& nodes = graph.nodes();
        const int current = nodes.size() - 1;
        const int separation = std::max(2, minSeparation);
        if (current < separation || maxCandidates <= 0 || searchRadius <= 0) return false;
        const auto& scan = graph.scans()[current];
        if (scan.points.empty()) return false;
        for (const auto& edge : graph.edges()) {
            if ((edge.toId() == current && edge.fromId() < current - 1) ||
                (edge.fromId() == current && edge.toId() < current - 1)) return false;
        }

        std::vector<std::pair<double, int>> candidates;
        const auto& pose = nodes[current];
        for (int id = 0; id <= current - separation; ++id) {
            if (graph.scans()[id].points.empty()) continue;
            const double distance = std::hypot(pose.x() - nodes[id].x(), pose.y() - nodes[id].y());
            if (distance <= searchRadius) candidates.emplace_back(distance, id);
        }
        const int count = std::min(maxCandidates, (int) candidates.size());
        std::partial_sort(candidates.begin(), candidates.begin() + count, candidates.end());

        for (int k = 0; k < count; ++k) {
            const int id = candidates[k].second;
            const Eigen::Matrix3d delta = nodes[id].inverse().toMatrix() * pose.toMatrix();
            const Pose2D guess(delta(0, 2), delta(1, 2), std::atan2(delta(1, 0), delta(0, 0)));
            const auto result = icp.align(scan, graph.scans()[id], guess);
            if (!result.converged || result.rmse > maxRmse || result.overlap < minOverlap ||
                !result.information.allFinite() || !result.transformation.toMatrix().allFinite()) continue;

            graph.addEdge(id, current, result.transformation, result.information);
            return true;
        }
        return false;
    }
}
