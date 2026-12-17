cmake_minimum_required(VERSION 3.16)
project(graphslam LANGUAGES CXX)

find_package(Eigen3 CONFIG REQUIRED)

add_library(graphslam
    src/dataset_reader.cpp
    src/edge.cpp
    src/graph_builder.cpp
    src/graph_optimizer.cpp
    src/graph_slam.cpp
    src/icp.cpp
    src/loop_closure.cpp
    src/pose2d.cpp
    src/pose_graph.cpp
)
target_compile_features(graphslam PUBLIC cxx_std_17)
target_include_directories(graphslam PUBLIC include)
target_link_libraries(graphslam PUBLIC Eigen3::Eigen)

add_executable(graphslam_visualizer examples/visualize.cpp)
target_link_libraries(graphslam_visualizer PRIVATE graphslam)
