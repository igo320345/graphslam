#include <graphslam/pose2d.hpp>

namespace graphslam {
    Pose2D::Pose2D() {
        x_ = 0.0;
        y_ = 0.0;
        theta_ = 0.0;
    }
    Pose2D::Pose2D(double x, double y, double theta) {
        x_ = x;
        y_ = y;
        theta_ = theta;
    }

    Eigen::Matrix3d Pose2D::toMatrix() const {
        double c = std::cos(theta_);
        double s = std::sin(theta_);

        return Eigen::Matrix3d{{c, -s, x_}, 
                                {s, c, y_}, 
                                {0, 0, 1}};
    }

    Pose2D Pose2D::inverse() const {
        double c = std::cos(theta_);
        double s = std::sin(theta_);
        double x = -c * x_ - s * y_;
        double y = s * x_  - c * y_;

        return Pose2D(x, y, -theta_);
    }
}