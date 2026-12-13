cmake_minimum_required(VERSION 3.16)
project(graphslam LANGUAGES CXX)

find_package(Eigen3 CONFIG REQUIRED)

add_library(graphslam src/pose2d.cpp src/pose_graph.cpp src/graph_builder.cpp src/graph_optimizer.cpp src/edge.cpp)
target_compile_features(graphslam PUBLIC cxx_std_17)
target_include_directories(graphslam PUBLIC include)
target_link_libraries(graphslam PUBLIC Eigen3::Eigen)

add_executable(graphslam_demo src/main.cpp)
target_link_libraries(graphslam_demo PRIVATE graphslam)

add_executable(graphslam_visualizer examples/visualize.cpp)
target_link_libraries(graphslam_visualizer PRIVATE graphslam)

include(CTest)
if(BUILD_TESTING)
    add_executable(graph_builder_test tests/graph_builder_test.cpp)
    target_link_libraries(graph_builder_test PRIVATE graphslam)
    add_test(NAME graph_builder COMMAND graph_builder_test)
endif()

if(BUILD_TESTING)
    add_executable(graph_optimizer_test tests/graph_optimizer_test.cpp)
    target_link_libraries(graph_optimizer_test PRIVATE graphslam)
    add_test(NAME graph_optimizer COMMAND graph_optimizer_test)
endif()
