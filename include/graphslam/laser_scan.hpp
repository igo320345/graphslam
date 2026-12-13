#pragma once

#include <Eigen/Core>
#include <vector>

namespace graphslam {
    struct LaserScan {
        double timestamp = 0;
        std::vector<Eigen::Vector2d> points; // Robot frame, meters.
    };
}
