#pragma once

#include <fstream>
#include <string>

#include "laser_scan.hpp"
#include "pose2d.hpp"

namespace graphslam {
    class DatasetReader {
        public:
            explicit DatasetReader(const std::string& path) : input_(path) {}
            bool next(Pose2D& odometry, LaserScan& scan);
            bool finished() const { return input_.eof() && !invalid_; }
        private:
            std::ifstream input_;
            bool invalid_ = false;
    };
}
