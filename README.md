# 2D Graph SLAM

An educational C++17 implementation of 2D pose graph SLAM using Eigen. Follow a laser scan from its initial wheel odometry prediction through point-to-line ICP, graph construction, and loop closure. The interactive replay shows how each constraint contributes to the sparse optimization system and how much uncertainty remains in the final poses.

![MIT Stata Center replay with the robot in orange, the optimized trajectory in teal, and loop closures in purple](docs/graph-slam.gif)

The replay shows 544 poses and 214 loop closures from the [MIT Stata Center dataset](https://projects.csail.mit.edu/stata/downloads.html). Each purple link marks a loop closure that triggered graph optimization.

## Build and run

You need a C++17 compiler, CMake 3.16 or newer, and Eigen with its CMake package. The repository includes [synchronized scans and wheel odometry](dataset/stata.txt), so you can run the replay without ROS or a separate dataset download.

Run these commands from the project root on macOS or Linux.

~~~sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/graphslam_visualizer build/stata.html dataset/stata.txt
~~~

Open `build/stata.html` in a browser. The file works offline.

| Control | What to look for |
| --- | --- |
| **Build graph** | Step through odometry prediction, scan alignment, and edge insertion with the arrow buttons. |
| **Next optimization** | Compare poses and Huber cost before and after a loop closure triggers optimization. |
| **Matrices** | Select an edge to trace its contribution to the Jacobian and Hessian. |
| **Final map** | Use the pose slider to inspect individual 95% position ellipses. |

For a small synthetic example, run `./build/graphslam_visualizer build/demo.html`. This replay shows individual Gauss–Newton iterations on a perturbed odometry chain.

### Dataset format

Each line contains one scan and its synchronized absolute odometry pose. The timestamp is in seconds, distances are in meters, and yaw is in radians. Scan points are Cartesian coordinates in the robot frame.

```text
timestamp odom_x odom_y odom_yaw point_count x0 y0 x1 y1 ...
```

The [visualizer](examples/visualize.cpp) uses the Stata laser origin of $(0.275, 0)$ m for range filtering. Adjust `filter.sensorOrigin` for a different sensor mounting position.

## How the graph grows

1. **Start at the origin.** The first accepted scan anchors pose zero. The builder stores the scan and keeps the odometry reading for the next prediction.
2. **Align consecutive scans.** Relative wheel odometry initializes ICP against the last accepted scan. Only the ICP measurement becomes a graph constraint. If alignment fails, the builder skips the measurement and keeps the same reference.
3. **Insert the pose and edge.** The builder composes the latest corrected pose with the ICP transform. The same transform becomes the sequential edge measurement, so the new edge starts with zero residual up to rounding.
4. **Check for a loop.** By default, the detector tries up to three nearby poses within 0.5 m and at least 50 pose indices back. It seeds ICP from the graph poses and accepts the first converged match with at least 60% overlap and at most 0.05 m point-to-line RMSE.
5. **Optimize on loop closure.** Adding a loop edge immediately triggers a full sparse Gauss–Newton solve. Otherwise, processing continues with the next scan. The solver keeps pose zero fixed throughout.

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
| [GraphOptimizer](src/graph_optimizer.cpp) | Applies Huber weights, solves the sparse Gauss–Newton system, and estimates pose covariances. |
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

## Explore matrix sparsity

![Loop closure from pose 137 to 313 highlighted across the Stata pose graph, adjacency matrix, Jacobian and Hessian](docs/matrix-sparsity.png)

The orange loop closure connects poses 137 and 313. Its endpoints nearly overlap on the map, but their pose IDs are far apart. This puts the two off-diagonal Hessian blocks far from the main diagonal.

Open **Matrices** at the start of the replay to jump to the first loop closure. At any other step it keeps the current graph. Click an edge or a matrix entry, or use **Selected edge** to trace a single constraint across the four panels. The replay controls also work in this view.

- **Adjacency** marks both $(i,j)$ and $(j,i)$ for an edge between poses $i$ and $j$.
- **Jacobian** stacks the three residual components of each edge in insertion order. Each edge touches at most two pose blocks.
- **Hessian** shows the block pattern of $J^T W J$. Each edge contributes to its endpoints' diagonal blocks and couples the two endpoints through symmetric off-diagonal blocks.

Clear **Include loop closures** to see the sequential chain and its block-tridiagonal Hessian. Clear **Fix pose 0** to see the full system before anchoring. With the anchor enabled, edge 0 → 1 contributes only to pose 1 in the reduced system. Both switches affect the diagram only.

Dimensions count scalar rows and columns. Each mark in the Jacobian and Hessian represents a structural $3 \times 3$ block, which can contain individual zeros. The final Stata graph has 544 poses and 757 edges. Its anchored Hessian occupies 2,055 of 294,849 possible blocks (0.70%).

## Pose marginal covariance

![Optimized Stata trajectory with 95% position ellipses and a close-up of pose 137 in world coordinates](docs/pose-covariance.png)

The orange ellipse at pose 137 has semi-axes of 21.7 cm and 4.8 cm. Its tilt shows that the estimated errors in $x$ and $y$ are positively correlated.

Call `slam.computeMarginalCovariances()` or `optimizer.computeMarginalCovariances(graph)` to get one world-frame covariance block per pose in $(x,y,\theta)$ order. Pose zero is fixed and has zero covariance. An empty result indicates an empty graph or a failed solve.

The optimizer rebuilds the anchored Gauss–Newton Hessian at the current poses using the current Huber weights. For each free pose, $E_i$ selects its three columns of the identity matrix. One sparse Cholesky factorization serves all the solves.

$$
H Y_i=E_i,\qquad \Sigma_i \approx E_i^\top Y_i=(H^{-1})_{ii}.
$$

This includes coupling to other poses without storing the full inverse. The replay computes marginals once for the final graph. The position block's eigenvectors orient each ellipse and its eigenvalues give semi-axis lengths $\sqrt{5.991\lambda_k}$ in meters. The 95% interpretation assumes a local Gaussian model with fixed robust weights. Actual coverage depends on the measurement noise model and correlations between edges.

## Possible extensions

- Cache filtered keyframes and recover tracking after repeated ICP failures.
- Check overlap in both directions and verify loop closures with reverse alignment.
- Add Levenberg–Marquardt damping and reject steps that increase the cost.
- Implement scan-to-submap registration.
- Add online keyframe selection, occupancy grids, and incremental optimization.
- Evaluate trajectory error and loop closure precision against reference data.

## References

- Giorgio Grisetti, Rainer Kümmerle, Cyrill Stachniss, and Wolfram Burgard, [A Tutorial on Graph-Based SLAM](https://doi.org/10.1109/MITS.2010.939925).
- Cyrill Stachniss, video lectures on [Graph-based SLAM using Pose Graphs](https://www.youtube.com/watch?v=uHbRKvD8TWg) and [Robust Least Squares for Graph-Based SLAM](https://www.youtube.com/watch?v=z60RbiY18I8).
- Federico Sarrocco, [Graph SLAM — From Theory to Implementation](https://federicosarrocco.com/blog/graph-slam-tutorial).
- Andrea Censi, [An Accurate Closed-Form Estimate of ICP’s Covariance](https://censi.science/pub/research/2007-icra-icpcov.pdf).
