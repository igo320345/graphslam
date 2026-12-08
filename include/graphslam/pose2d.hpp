#pragma once

#include <Eigen/Geometry>

namespace graphslam {
        class Pose2D {
        public:
            Pose2D();
            Pose2D(double x, double y, double theta);
            Eigen::Matrix3d toMatrix() const;
            Pose2D inverse() const;

            double x() const { return x_; }
            double y() const { return y_; }
            double theta() const { return theta_; }
        private:
            double x_;
            double y_;
            double theta_;            
    };
}