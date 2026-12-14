#include <graphslam/graph_slam.hpp>
#include <graphslam/utils.hpp>
#include <charconv>
#include <string_view>
#include "playback.hpp"
#include <graphslam/dataset_reader.hpp>
#include <iomanip>
#include <graphslam/graph_optimizer.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace graphslam;

struct Frame {
    PoseGraph graph;
    std::string label;
    double error;
};

std::vector<Frame> buildFrames() {
    PoseGraph graph;
    graph.addNode({});
    // Record a frame after each individual solver iteration.
    const OptimizerConfig config;
    auto singleStep = config;
    singleStep.maxIterations = 1;
    GraphOptimizer optimizer(singleStep);
    std::vector<Frame> frames;
    auto record = [&](const PoseGraph& graph, const std::string& label) {
        frames.push_back({graph, label, optimizer.computeError(graph)});
    };

    record(graph, "Start at the fixed origin");
    for (int i = 0; i < 12; ++i) {
        const auto& pose = graph.nodes().back();
        graph.addNode({pose.x() + std::cos(pose.theta()), pose.y() + std::sin(pose.theta()),
                       pose.theta() + 0.30});
        graph.addEdge(i, i + 1, {1, 0, 0.30}, Eigen::Matrix3d::Identity());
        record(graph, "Build / odometry measurement " + std::to_string(i + 1));
    }

    // An odometry chain starts at its exact solution. Offset the initial guesses
    // so the optimizer has a visible correction to make with those same edges.
    for (size_t id = 1; id < graph.nodes().size(); ++id) {
        const auto& p = graph.nodes()[id];
        graph.setPose(id, {p.x() + 0.16 * id, p.y() - 0.10 * id,
                           p.theta() + 0.40 * std::sin(0.25 * id)});
    }
    record(graph, "Optimize / perturbed initial guesses");
    for (int iter = 1; iter <= config.maxIterations; ++iter) {
        const double before = frames.back().error;
        const double after = optimizer.optimize(graph);
        record(graph, "Optimize / iteration " + std::to_string(iter));
        if (std::abs(before - after) <= config.errorTolerance) break;
    }
    return frames;
}

void writePlayback(std::ostream& out, const std::vector<Frame>& frames) {
    double xmin = 0, xmax = 0, ymin = 0, ymax = 0;
    for (const auto& frame : frames) {
        for (const auto& p : frame.graph.nodes()) {
            xmin = std::min(xmin, p.x());
            xmax = std::max(xmax, p.x());
            ymin = std::min(ymin, p.y());
            ymax = std::max(ymax, p.y());
        }
    }
    const double scale = std::min(560 / (xmax - xmin + 1), 360 / (ymax - ymin + 1));
    auto x = [&](const Pose2D& p) { return 320 + scale * (p.x() - (xmin + xmax) / 2); };
    auto y = [&](const Pose2D& p) { return 210 - scale * (p.y() - (ymin + ymax) / 2); };

    out << R"(<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Pose graph playback</title>
<style>
body{max-width:760px;margin:3rem auto;padding:0 1rem;font:16px/1.5 system-ui;color:#192f34}
svg{display:block;width:100%;background:#f2f7f5;border-radius:12px}
line{stroke:#178373;stroke-width:2}.heading{stroke:#193d48;stroke-width:2.5}
circle{fill:#128371}.anchor{fill:#ab4709}button,input{vertical-align:middle}input{width:55%}
button{padding:.4rem 1rem}text{font:14px system-ui}
</style><h1>Pose graph playback</h1>
<p>Dots are poses. Lines connect odometry constraints. Short ticks show heading.
The orange origin stays fixed. World x points right and y points up.</p>
<svg viewBox="0 0 640 420" role="img" aria-label="Pose graph at selected step">)";
    for (size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        const auto& nodes = frame.graph.nodes();
        out << "<g class='frame' style='display:" << (i == 0 ? "inline" : "none")
            << "' data-label='" << frame.label << "' data-error='" << frame.error
            << "' data-count='" << nodes.size() << " poses / " << frame.graph.edges().size() << " edges'>";
        auto line = [&](double x1, double y1, double x2, double y2, const char* cls) {
            out << "<line class='" << cls << "' x1='" << x1 << "' y1='" << y1
                << "' x2='" << x2 << "' y2='" << y2 << "'/>";
        };
        for (const auto& e : frame.graph.edges()) {
            const auto& a = nodes.at(e.fromId());
            const auto& b = nodes.at(e.toId());
            line(x(a), y(a), x(b), y(b), "edge");
        }
        for (size_t id = 0; id < nodes.size(); ++id) {
            const auto& p = nodes[id];
            line(x(p), y(p), x(p) + 13 * std::cos(p.theta()),
                 y(p) - 13 * std::sin(p.theta()), "heading");
            out << "<circle class='" << (id == 0 ? "anchor" : "pose") << "' cx='" << x(p)
                << "' cy='" << y(p) << "' r='4'><title>Pose " << id << "</title></circle>";
        }
        out << "</g>\n";
    }
    out << R"(</svg><h2 id="stage"></h2><p id="stats"></p>
<button id="play">Play</button> <input type="range" min="0" value="0" id="step" aria-label="Playback step">
<script>
const frames = [...document.querySelectorAll('.frame')];
const step = document.querySelector('#step'), play = document.querySelector('#play');
step.max = frames.length - 1;
let timer;
function show(i) {
    step.value = i;
    frames.forEach((frame, j) => frame.style.display = j === i ? 'inline' : 'none');
    const data = frames[i].dataset;
    document.querySelector('#stage').textContent = data.label;
    document.querySelector('#stats').textContent = data.count + ' / Weighted squared error: ' + Number(data.error).toPrecision(4);
}
function stop() { clearInterval(timer); timer = null; play.textContent = 'Play'; }
step.oninput = () => { stop(); show(Number(step.value)); };
play.onclick = () => {
    if (timer) { stop(); return; }
    if (+step.value === frames.length - 1) show(0);
    play.textContent = 'Pause';
    timer = setInterval(() => {
        show(+step.value + 1);
        if (+step.value === frames.length - 1) stop();
    }, 750);
};
show(0);
</script></html>)";
}

void writePoses(std::ostream& out, const PoseGraph& graph) {
    out << "[";
    for (const auto& p : graph.nodes())
        out << "[" << p.x() << "," << p.y() << "," << p.theta() << "],";
    out << "]";
}

bool writeDataset(std::ostream& out, const std::string& path, const ICP& icp, int interval) {
    DatasetReader reader(path);
    GraphSLAM slam(interval, icp);
    const auto& trajectory = slam.graph();
    Pose2D odometry;
    LaserScan scan;
    Eigen::Matrix3d origin;
    int count = 0;
    out << playback << "const scans=[], updates=[], predictions=[];\n";
    auto writeUpdate = [&](const OptimizationUpdate& update) {
        out << "updates.push([" << count - 1 << "," << update.before << "," << update.after << ",";
        writePoses(out, trajectory);
        out << "]);\n";
    };
    while (reader.next(odometry, scan)) {
        if (count++ == 0) origin = odometry.inverse().toMatrix();
        const Pose2D pose = toPose(origin * odometry.toMatrix());
        const bool accepted = slam.processMeasurement(odometry, scan);
        const int id = accepted ? static_cast<int>(trajectory.nodes().size()) - 1 : -1;
        out << "scans.push([" << scan.timestamp << ",[" << pose.x() << "," << pose.y() << ","
            << pose.theta() << "]," << id << ",[";
        for (const auto& point : scan.points) out << point.x() << "," << point.y() << ",";
        out << "]]);\n";
        if (!accepted) continue;
        const auto& predicted = slam.prediction();
        out << "predictions.push([" << predicted.x() << "," << predicted.y()
            << "," << predicted.theta() << "]);\n";
        if (slam.lastUpdate()) writeUpdate(*slam.lastUpdate());
    }
    if (!reader.finished() || count == 0) return false;
    if (auto update = slam.finish()) writeUpdate(*update);
    out << "const loops=[";
    for (const auto& edge : trajectory.edges()) {
        if (edge.type() == EdgeType::LoopClosure)
            out << "[" << edge.fromId() << "," << edge.toId() << "],";
    }
    out << "];const edges=[";
    for (const auto& edge : trajectory.edges()) {
        if (edge.type() != EdgeType::Sequential) continue;
        const auto& m = edge.measurement();
        out << "[" << m.x() << "," << m.y() << "," << m.theta() << "],";
    }
    out << "];\n" << controls;
    return true;
}

int main(int argc, char** argv) {
    int interval = 10;
    if (argc > 3) {
        const std::string_view value(argv[3]);
        const auto end = value.data() + value.size();
        const auto parsed = std::from_chars(value.data(), end, interval);
        if (argc > 4 || parsed.ec != std::errc{} || parsed.ptr != end || interval < 1) {
            std::cerr << "Expected a positive integer optimization interval.\n";
            return 1;
        }
    }
    const std::string path = argc > 1 ? argv[1] : "graph-playback.html";
    std::ofstream out(path);
    if (argc > 2) {
        out << std::setprecision(16);
        ScanFilter filter;
        filter.sensorOrigin = {0.275, 0.0}; // Stata base_laser_link in base_footprint.
        const ICP icp(0.1, 100, 0.02, filter);
        if (!writeDataset(out, argv[2], icp, interval)) {
            std::cerr << "Cannot read dataset " << argv[2] << '\n';
            return 1;
        }
    } else if (out) {
        writePlayback(out, buildFrames());
    }
    out.close();
    if (!out) {
        std::cerr << "Could not write " << path << '\n';
        return 1;
    }
    std::cout << "Open " << path << " in your browser.\n";
}
