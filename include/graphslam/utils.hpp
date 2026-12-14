#pragma once

#include <cmath>

#include "pose2d.hpp"

namespace graphslam {
    inline double wrap(double angle) {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    inline Pose2D toPose(const Eigen::Matrix3d& transform) {
        return {transform(0, 2), transform(1, 2), std::atan2(transform(1, 0), transform(0, 0))};
    }
}
