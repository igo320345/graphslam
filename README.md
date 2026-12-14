# 2D Graph SLAM

A C++17 implementation of pose graph SLAM using Eigen, wheel odometry, and 2D LiDAR. Wheel odometry predicts the next pose. Point-to-point ICP aligns consecutive scans and supplies the graph constraints. When the robot revisits an area, ICP also checks nearby historical scans for loop closures.

![MIT Stata Center replay with the robot in orange, the optimized trajectory in teal, and loop closures in purple](docs/graph-slam.gif)

Each frame shows the graph after an optimization update. This run used 544 keyframes from the [MIT Stata Center dataset](https://projects.csail.mit.edu/stata/downloads.html) and added 147 loop closures.

## Build and run

Install a C++17 compiler, CMake 3.16 or newer, and Eigen with its CMake package. Run these commands from the project root.

~~~sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/graphslam_visualizer build/stata.html dataset/stata.txt 10
~~~

Open **build/stata.html** in a browser. Use the arrow buttons to step through odometry prediction, ICP alignment, and edge insertion. **Next optimization** jumps to the next pose correction.

The last argument sets the number of accepted sequential edges between optimizations. It defaults to 10. Use 1 to optimize after every new edge. The final update includes any remaining edges.

## Project structure

Public headers live in [include/graphslam](include/graphslam) and implementations in [src](src).

| Component | Responsibility |
| --- | --- |
| [GraphSLAM](src/graph_slam.cpp) | Coordinates measurement processing, loop detection, and periodic optimization. |
| [GraphBuilder](src/graph_builder.cpp) | Predicts poses and adds scans and sequential ICP edges. |
| [PoseGraph](src/pose_graph.cpp), [Pose2D](src/pose2d.cpp), [Edge](src/edge.cpp) | Store poses, scans, and constraints and compute edge residuals and Jacobians. |
| [ICP](src/icp.cpp) | Filters scans, finds nearest neighbors, fits a rigid transform with SVD, and estimates covariance. |
| [LoopClosure](src/loop_closure.cpp) | Searches historical poses and checks ICP convergence, overlap, and registration error. |
| [GraphOptimizer](src/graph_optimizer.cpp) | Builds and solves the sparse Gauss–Newton system. |
| [DatasetReader](src/dataset_reader.cpp) and [visualizer](examples/visualize.cpp) | Read synchronized measurements and export an interactive HTML replay. |

## Key equations

**Pose prediction.** Let $X_i=(R_i,t_i)$ map robot coordinates into the world and let $O_i$ be the wheel odometry pose. The motion between accepted scans initializes both the new pose and ICP.

$$
\Delta O_{ij}=O_i^{-1}O_j,\qquad X_j^{(0)}=X_i\Delta O_{ij}
$$

**Scan matching.** ICP maps points $p_k$ from the current scan $j$ into the previous scan $i$. For fixed target correspondences $q_k$, the rigid fit solves

$$
Z_{ij}=\underset{R\in SO(2),\,t\in\mathbb{R}^2}{\arg\min}
\sum_k \lVert Rp_k+t-q_k\rVert^2.
$$

The edge stores this transform and its information matrix $\Omega_{ij}=\Sigma_{ij}^{-1}$. The covariance estimate uses Censi's fixed-correspondence method with independent, isotropic Cartesian point noise.

**Graph optimization.** For a measured translation $t_{ij}$ and yaw $\theta_{ij}$, the edge residual is expressed in frame $i$.

$$
e_{ij}=
\begin{bmatrix}
R_i^\top(t_j-t_i)-t_{ij}\\
\operatorname{wrap}(\theta_j-\theta_i-\theta_{ij})
\end{bmatrix}
$$

Pose zero stays fixed at the origin. With $J_{ij}$ denoting the residual Jacobian over the free poses, each Gauss–Newton iteration solves

$$
H\Delta x=-b,\qquad
H=\sum_{ij}J_{ij}^\top\Omega_{ij}J_{ij},\qquad
b=\sum_{ij}J_{ij}^\top\Omega_{ij}e_{ij}.
$$

Loop closures connect distant parts of the trajectory, allowing the optimizer to distribute accumulated drift across multiple poses.

## Future upgrades

- Cache filtered keyframes and recover tracking after repeated ICP failures.
- Add explicit edge types, symmetric overlap checks, and bidirectional loop verification.
- Add Huber weighting for loop closures and Levenberg–Marquardt damping.
- Implement point-to-line ICP and scan-to-submap registration.
- Add online keyframe selection, occupancy grids, and incremental optimization.
- Automate Jacobian checks and evaluate trajectory error and loop closure precision against reference data.

## References

- Giorgio Grisetti, Rainer Kümmerle, Cyrill Stachniss, and Wolfram Burgard, [A Tutorial on Graph-Based SLAM](https://doi.org/10.1109/MITS.2010.939925).
- Cyrill Stachniss, video lectures on [Graph-based SLAM using Pose Graphs](https://www.youtube.com/watch?v=uHbRKvD8TWg) and [Robust Least Squares for Graph-Based SLAM](https://www.youtube.com/watch?v=z60RbiY18I8).
- Federico Sarrocco, [Graph SLAM — From Theory to Implementation](https://federicosarrocco.com/blog/graph-slam-tutorial).
- Andrea Censi, [An Accurate Closed-Form Estimate of ICP’s Covariance](https://censi.science/pub/research/2007-icra-icpcov.pdf).
