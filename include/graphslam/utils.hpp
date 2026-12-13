#pragma once

#include <cmath>
#include <Eigen/SparseCholesky>

namespace {
    double wrap(double angle) {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    void appendBlock(std::vector<Eigen::Triplet<double>>& entries, int row, int col, const Eigen::Matrix3d& block) {
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                entries.emplace_back(row + i, col + j, block(i, j));
    }
}