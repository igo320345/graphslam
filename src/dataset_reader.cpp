#include <graphslam/dataset_reader.hpp>
#include <sstream>

namespace graphslam {
    bool DatasetReader::next(Pose2D& odometry, LaserScan& scan) {
        std::string line;
        if (invalid_ || !std::getline(input_, line)) return false;
        // One row per scan: time x y yaw count x0 y0 x1 y1 ...
        std::istringstream row(line);
        double x, y, yaw;
        int count;
        invalid_ = true;
        if (!(row >> scan.timestamp >> x >> y >> yaw >> count) ||
            count < 3 || count > 100000) return false;
        scan.points.resize(count);
        for (auto& point : scan.points) {
            if (!(row >> point.x() >> point.y()) || !point.allFinite()) return false;
        }
        row >> std::ws;
        if (!row.eof()) return false;
        odometry = Pose2D(x, y, yaw);
        invalid_ = false;
        return true;
    }
}
