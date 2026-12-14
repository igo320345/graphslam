#pragma once

#include "icp.hpp"
#include "pose_graph.hpp"

namespace graphslam {
    class LoopClosure {
        public:
            double searchRadius = 0.5;
            int minSeparation = 50;
            int maxCandidates = 3;
            double maxRmse = 0.05;
            double minOverlap = 0.6;

            bool detectLoopClosure(PoseGraph& graph, const ICP& icp) const;
    };
}
