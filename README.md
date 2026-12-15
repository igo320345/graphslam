# 2D Graph SLAM

A C++17 implementation of pose graph SLAM using Eigen, wheel odometry, and 2D LiDAR. Wheel odometry initializes point-to-line ICP. The resulting scan alignment initializes the next pose and supplies the sequential edge. When the robot revisits an area, ICP also checks nearby historical scans for loop closures.

![MIT Stata Center replay with the robot in orange, the optimized trajectory in teal, and loop closures in purple](docs/graph-slam.gif)

The replay shows 544 poses and 214 loop closures from the [MIT Stata Center dataset](https://projects.csail.mit.edu/stata/downloads.html). Each purple link marks a loop closure that triggered graph optimization.

## Build and run

Install a C++17 compiler, CMake 3.16 or newer, and Eigen with its CMake package. Run these commands from the project root.

~~~sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/graphslam_visualizer build/stata.html dataset/stata.txt
~~~

Open **build/stata.html** in a browser. Use the arrow buttons to step through odometry prediction, ICP alignment, and edge insertion. **Next optimization** jumps to the next pose correction.

## How the graph grows

1. **Start at the origin.** The first accepted scan anchors pose zero. The builder stores the scan and its wheel odometry reading.
2. **Align consecutive scans.** Relative wheel odometry seeds ICP against the last accepted scan. If alignment fails, the builder skips the measurement and keeps the same reference.
3. **Insert the pose and edge.** The builder composes the latest corrected pose with the ICP transform. The same transform becomes the sequential edge measurement, so the new edge starts with zero residual up to rounding.
4. **Check for a loop.** By default, the detector tries up to three nearby poses within 0.5 m and at least 50 pose indices back. It seeds ICP from the graph poses and accepts the first converged match with at least 60% overlap and at most 0.05 m point-to-line RMSE.
5. **Optimize on loop closure.** Adding a loop edge immediately triggers a full sparse Gauss–Newton solve. Otherwise, processing continues with the next scan. There is no interval timer or final optimization pass.

The replay shows **Huber cost** before and after each solve on the same graph. This total measures how well the poses satisfy all current constraints. It can grow as edges accumulate, even when individual matches are good. Measuring trajectory accuracy requires a reference trajectory.

## Project structure

Public headers live in [include/graphslam](include/graphslam) and implementations in [src](src).

| Component | Responsibility |
| --- | --- |
| [GraphSLAM](src/graph_slam.cpp) | Coordinates measurement processing, loop detection, and optimization on loop closure. |
| [GraphBuilder](src/graph_builder.cpp) | Initializes poses from ICP and stores scans and sequential edges. |
| [PoseGraph](src/pose_graph.cpp), [Pose2D](src/pose2d.cpp), [Edge](src/edge.cpp) | Store poses, scans, and constraints and compute edge residuals and Jacobians. |
| [ICP](src/icp.cpp) | Filters scans, estimates local normals with PCA, fits a rigid transform with Gauss–Newton, and estimates covariance. |
| [LoopClosure](src/loop_closure.cpp) | Searches historical poses and checks ICP convergence, overlap, and registration error. |
| [GraphOptimizer](src/graph_optimizer.cpp) | Applies a Huber kernel to both edge types and solves the sparse Gauss–Newton system. |
| [DatasetReader](src/dataset_reader.cpp) and [visualizer](examples/visualize.cpp) | Read synchronized measurements and export an interactive HTML replay. |

## Key equations

### Pose initialization

Let $X_i=(R_i,t_i)$ map robot coordinates into the world and let $O_i$ be the wheel odometry pose. The odometry change initializes ICP. Compose the resulting ICP measurement $Z_{ij}$ with the latest pose to initialize the new node.

$$
\Delta O_{ij}=O_i^{-1}O_j,\qquad X_j^{(0)}=X_i Z_{ij}
$$

### Point-to-line ICP

The 2D equivalent of point-to-plane ICP measures distance perpendicular to a local line. By default, the frontend keeps returns from 0.25 to 30 m and averages points in 5 cm grid cells. It estimates target normals using local PCA and discards neighborhoods that lack a clear line direction.

Each iteration uses brute-force nearest-neighbor search with a 10 cm distance limit. Overlap is the fraction of filtered source points with a match. Sequential alignment requires at least three matches and 25% overlap.

ICP maps points $p_k$ from the current scan $j$ into the previous scan $i$. For target points $q_k$ with unit normals $n_k$, the rigid fit minimizes squared perpendicular distances to the local lines.

$$
Z_{ij}=\underset{R\in SO(2),\,t\in\mathbb{R}^2}{\arg\min}
\sum_k \left[n_k^\top (Rp_k+t-q_k)\right]^2.
$$

For $u=Rp_k$ and $n_k=(n_x,n_y)$, the scalar residual has the following Jacobian with respect to additive translation and yaw increments.

$$
J_k=\begin{bmatrix}n_x & n_y & n_y u_x-n_x u_y\end{bmatrix}
$$

ICP solves a $3\times3$ Gauss–Newton system and recomputes matches after each step. It rejects poorly constrained fits, such as a scan of a single straight wall where motion along the wall is ambiguous.

The edge stores this transform and its information matrix $\Omega_{ij}=\Sigma_{ij}^{-1}$. The covariance estimate holds correspondences and estimated normals fixed and uses Censi's method with independent, isotropic Cartesian point noise (2 cm standard deviation by default).

### Robust pose graph optimization

For a measured translation $t_{ij}$ and yaw $\theta_{ij}$, the edge residual is expressed in frame $i$.

$$
e_{ij}=
\begin{bmatrix}
R_i^\top(t_j-t_i)-t_{ij}\\
\text{wrap}(\theta_j-\theta_i-\theta_{ij})
\end{bmatrix}
$$

The optimizer applies one Huber kernel to the Mahalanobis norm of each edge residual. The objective is

$$
r_{ij}=\sqrt{e_{ij}^\top\Omega_{ij}e_{ij}},\qquad
F(X)=\sum_{ij}\rho_{\delta_{ij}}(r_{ij}).
$$

$$
\rho_\delta(r)=
\begin{cases}
\tfrac{1}{2}r^2 & r\leq\delta \\
\delta(r-\tfrac{1}{2}\delta) & r>\delta
\end{cases}
\qquad
w_\delta(r)=
\begin{cases}
1 & r\leq\delta \\
\delta/r & r>\delta
\end{cases}
$$

[OptimizerConfig](include/graphslam/graph_optimizer.hpp) sets $\delta=5.0$ for sequential edges and $\delta=2.795$ for loop closures. These thresholds apply to the dimensionless norm. The smaller loop threshold reduces the influence of inconsistent loop matches sooner.

Each iteration recomputes the weights and uses $W_{ij}=w_{\delta_{ij}}(r_{ij})\Omega_{ij}$ in both terms of the sparse system. The geometric Jacobians $J_{ij}$ stay unchanged by the kernel.

$$
H\Delta x=-b,\qquad
H=\sum_{ij}J_{ij}^\top W_{ij}J_{ij},\qquad
b=\sum_{ij}J_{ij}^\top W_{ij}e_{ij}.
$$

Pose zero stays fixed at the origin. The optimizer solves for the remaining poses with sparse Cholesky factorization, adds the increments, and wraps each yaw angle. By default it stops after 20 iterations or when the absolute change in total Huber cost is at most $10^{-8}$.

## Future upgrades

- Cache filtered keyframes and recover tracking after repeated ICP failures.
- Check overlap in both directions and verify loop closures with reverse alignment.
- Add Levenberg–Marquardt damping and reject steps that increase the cost.
- Implement scan-to-submap registration.
- Add online keyframe selection, occupancy grids, and incremental optimization.
- Automate Jacobian checks and evaluate trajectory error and loop closure precision against reference data.

## References

- Giorgio Grisetti, Rainer Kümmerle, Cyrill Stachniss, and Wolfram Burgard, [A Tutorial on Graph-Based SLAM](https://doi.org/10.1109/MITS.2010.939925).
- Cyrill Stachniss, video lectures on [Graph-based SLAM using Pose Graphs](https://www.youtube.com/watch?v=uHbRKvD8TWg) and [Robust Least Squares for Graph-Based SLAM](https://www.youtube.com/watch?v=z60RbiY18I8).
- Federico Sarrocco, [Graph SLAM — From Theory to Implementation](https://federicosarrocco.com/blog/graph-slam-tutorial).
- Andrea Censi, [An Accurate Closed-Form Estimate of ICP’s Covariance](https://censi.science/pub/research/2007-icra-icpcov.pdf).
