# Gaussian Process Motion Prediction for Landmark EKF-SLAM

**Probabilistic Robotics | Machine Learning | Sensor Fusion | SLAM**

## Project Overview

This project investigates the integration of Gaussian Process (GP) regression into an Extended Kalman Filter for simultaneous localization and mapping (EKF-SLAM) using a simulated TurtleBot3 mobile robot.

Instead of relying exclusively on a conventional kinematic motion model, the implemented approach uses a learned probabilistic motion model to predict robot pose increments and incorporates LiDAR-based landmark observations to correct the joint state estimate.

The project was conducted across two consecutive academic specialization studies, progressing from motion prediction and coordinate frame analysis to a complete landmark-based EKF-SLAM implementation.

| | |
|---|---|
| Project Type | Academic Engineering Research |
| Technical Domain | Probabilistic Robotics and Machine Learning |
| Programming Language | Python |
| Robotics Framework | ROS 1 |
| Simulation Environment | Gazebo |
| Robot Platform | TurtleBot3 |
| Motion Model | Sparse Gaussian Process Regression |
| State Estimation | Extended Kalman Filter |
| Sensor | 2D LiDAR |
| Evaluation Metrics | ATE, NEES, RMSE, R² |

## Technical Contributions

- Gaussian Process regression for differential-drive robot motion prediction.
- Investigation of robot-relative and world-relative coordinate representations.
- Integration of sparse Gaussian Process inference into EKF-SLAM.
- LiDAR-based landmark extraction using DBSCAN and geometric corner detection.
- Landmark association using Mahalanobis distance.
- Dynamic expansion of the joint robot and landmark state.
- Probabilistic sensor fusion and covariance propagation.
- Experimental trajectory evaluation and statistical consistency analysis.

## 1. Gaussian Process Motion Prediction

### Motion Model and Coordinate Frames

The first specialization study investigated the prediction of incremental robot motion using Gaussian Process regression.

A central challenge was the relationship between robot-relative velocity measurements and world-relative pose increments. Identical forward velocities can produce different global displacements depending on the robot's orientation.

To address this relationship, the linear velocity is transformed into the world coordinate frame before motion prediction.

```text
vₓ = v · cos(θ)
vᵧ = v · sin(θ)
```

The learned motion model predicts incremental changes in the robot pose:

```text
Δp = [Δx, Δy, Δθ]ᵀ
```

Gaussian Process regression provides both a predicted motion increment and an associated predictive uncertainty, which can subsequently contribute to probabilistic state estimation.

### Motion Prediction Results

<table>
  <tr>
    <th>Translation Δx</th>
    <th>Translation Δy</th>
    <th>Rotation Δθ</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/Δx_comparison_plot.png" width="100%" alt="Gaussian Process prediction of X displacement">
    </td>
    <td align="center">
      <img src="docs/assets/Δy_comparison_plot.png" width="100%" alt="Gaussian Process prediction of Y displacement">
    </td>
    <td align="center">
      <img src="docs/assets/Δθ_comparison_plot.png" width="100%" alt="Gaussian Process prediction of angular displacement">
    </td>
  </tr>
</table>

*Figure 1: Gaussian Process motion predictions compared against ground truth for translational and rotational pose increments.*

| Motion Component | R² | RMSE |
|---|---:|---:|
| Δx | 0.9999 | 0.0000 m |
| Δy | 0.9999 | 0.0000 m |
| Δθ | 0.9976 | 0.0007 rad |

The evaluated motion predictions demonstrate close agreement with the corresponding ground truth values. Translational RMSE values are rounded to four decimal places and do not imply zero prediction error.

Accurate individual motion predictions do not necessarily guarantee accurate long-term localization, as prediction errors and uncertainty can accumulate throughout the SLAM process.

## 2. Gaussian Process-Based EKF-SLAM

The second specialization study extended the learned motion model into a landmark-based SLAM system.

Unlike localization within a predefined landmark map, EKF-SLAM simultaneously estimates the robot pose and the positions of previously unknown environmental landmarks.

The joint state vector is represented as:

```text
X = [x, y, θ, l₁ₓ, l₁ᵧ, ..., lₙₓ, lₙᵧ]ᵀ
```

The state and covariance matrix expand dynamically as new landmarks are observed.

### Prediction

The prediction stage uses odometry measurements as inputs to a pretrained sparse Gaussian Process model.

The predicted motion increment updates the robot pose, while model uncertainty and process noise contribute to covariance propagation.

### Landmark Extraction

Environmental landmarks are extracted from two-dimensional LiDAR measurements.

The implemented feature extraction pipeline consists of:

1. Conversion of LiDAR measurements into Cartesian coordinates.
2. Spatial clustering using DBSCAN.
3. Geometric corner detection based on neighboring scan points.
4. Conversion of detected landmarks into range and bearing observations.

### Data Association and Correction

Observed landmarks are associated with existing landmark estimates using Mahalanobis distance.

Matched observations contribute to the EKF correction step, updating both the robot pose and landmark estimates. Unmatched observations can initialize new landmarks within the joint state.

| Processing Stage | Implemented Method |
|---|---|
| Motion Prediction | Sparse Gaussian Process Regression |
| Sensor Processing | 2D LiDAR Point Extraction |
| Point Clustering | DBSCAN |
| Feature Detection | Geometric Corner Detection |
| Observation Model | Range and Bearing |
| Data Association | Mahalanobis Distance |
| State Correction | Extended Kalman Filter |
| Map Representation | Joint Robot and Landmark State |

The simulation also uses Gmapping and move_base for the navigation environment. The custom EKF-SLAM implementation maintains and publishes its own state estimates and diagnostics alongside this navigation stack.

## 3. Experimental Evaluation

The historical experimental study evaluated the integrated GP-based EKF-SLAM implementation across two different navigation trajectories, with 15 experimental runs per trajectory.

The estimated robot trajectories were compared against Gazebo ground truth.

Two primary evaluation metrics were used:

- **Absolute Trajectory Error (ATE):** Measures the positional discrepancy between the estimated and reference trajectories.
- **Normalized Estimation Error Squared (NEES):** Evaluates whether the estimated uncertainty is consistent with the observed estimation error.

### Statistical Performance

<table>
  <tr>
    <th>Path 1</th>
    <th>Path 2</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/Path_1_ATE_NEES_Boxplots_with_stats_and_median_and_mean.png" width="100%" alt="Path 1 ATE and NEES statistical evaluation">
    </td>
    <td align="center">
      <img src="docs/assets/Path_2_ATE_NEES_Boxplots_with_stats_and_median_and_mean.png" width="100%" alt="Path 2 ATE and NEES statistical evaluation">
    </td>
  </tr>
</table>

*Figure 2: Statistical distributions of ATE and NEES across the experimental runs for both navigation trajectories.*

| Evaluation Metric | Path 1 | Path 2 |
|---|---:|---:|
| Experimental Runs | 15 | 15 |
| Mean ATE | 0.80 m | 0.54 m |
| Median ATE | 0.63 m | 0.46 m |
| ATE Range | 0.37–2.28 m | 0.17–1.23 m |
| Mean NEES | 29.29 | 14.76 |
| Median NEES | 14.76 | 7.91 |
| Range of Per-Run Mean NEES | 4.95–183.18 | 1.12–63.41 |

The results demonstrate substantial variation in estimation accuracy and consistency across experimental runs.

Path 1 exhibits higher trajectory errors and NEES values, while Path 2 achieves lower median errors and a narrower distribution of estimation results.

The presence of outliers highlights the sensitivity of the integrated estimator to accumulated motion prediction errors, landmark observations and uncertainty modeling.

## 4. Trajectory Comparison

Selected experimental runs illustrate differences in localization performance across both navigation trajectories.

<table>
  <tr>
    <th>Path 1 — Run 8</th>
    <th>Path 1 — Run 3</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/Path_1_Run_8_GT_vs_EKF_path.png" width="100%" alt="Path 1 Run 8 trajectory comparison">
    </td>
    <td align="center">
      <img src="docs/assets/Path_1_Run_3_GT_vs_EKF_path.png" width="100%" alt="Path 1 Run 3 trajectory comparison">
    </td>
  </tr>
  <tr>
    <th>Path 2 — Run 2</th>
    <th>Path 2 — Run 13</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/Path_2_Run_2_GT_vs_EKF_path.png" width="100%" alt="Path 2 Run 2 trajectory comparison">
    </td>
    <td align="center">
      <img src="docs/assets/Path_2_Run_13_GT_vs_EKF_path.png" width="100%" alt="Path 2 Run 13 trajectory comparison">
    </td>
  </tr>
</table>

*Figure 3: Comparison of Gazebo ground truth and EKF-estimated trajectories for selected experimental runs with different estimation performance.*

The better-performing examples closely follow substantial portions of the reference trajectories. Other runs exhibit accumulated localization errors, trajectory deformation and increasing deviations from ground truth.

These comparisons illustrate the challenges of maintaining accurate state estimation over extended navigation sequences, even when individual motion predictions demonstrate high predictive accuracy.

## 5. Estimation Consistency

Trajectory accuracy alone does not determine the quality of a probabilistic state estimator. The estimated covariance must also adequately represent the uncertainty associated with the state estimate.

NEES was therefore used to investigate the statistical consistency of the estimated robot position.

<table>
  <tr>
    <th>Path 1 — Run 8</th>
    <th>Path 1 — Run 3</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/Path_1_Run_8_NEES_TimeSeries_Consistency.png" width="100%" alt="Path 1 Run 8 NEES consistency analysis">
    </td>
    <td align="center">
      <img src="docs/assets/Path_1_Run_3_NEES_TimeSeries_Consistency.png" width="100%" alt="Path 1 Run 3 NEES consistency analysis">
    </td>
  </tr>
  <tr>
    <th>Path 2 — Run 2</th>
    <th>Path 2 — Run 13</th>
  </tr>
  <tr>
    <td align="center">
      <img src="docs/assets/Path_2_Run_2_NEES_TimeSeries_Consistency.png" width="100%" alt="Path 2 Run 2 NEES consistency analysis">
    </td>
    <td align="center">
      <img src="docs/assets/Path_2_Run_13_NEES_TimeSeries_Consistency.png" width="100%" alt="Path 2 Run 13 NEES consistency analysis">
    </td>
  </tr>
</table>

*Figure 4: Temporal evolution of NEES for the selected experimental runs, including the 95% reference bounds used in the original evaluation.*

Several experimental runs exhibit NEES values substantially exceeding the upper reference bound of 7.38.

These observations indicate periods of estimator overconfidence, during which the estimated positional covariance does not adequately represent the observed localization error.

The results highlight the importance of uncertainty propagation, process noise modeling, measurement noise configuration and robust landmark association in probabilistic SLAM systems.

## 6. Engineering Findings and Limitations

The experimental investigation identified several important aspects of learned motion models and probabilistic state estimation:

- Consistent coordinate frame representations are essential for learning robot motion.
- High predictive accuracy for individual pose increments does not guarantee accurate long-term localization.
- Landmark observations provide additional information for correcting accumulated motion errors.
- Trajectory accuracy and covariance consistency must be evaluated separately.
- Estimator performance can vary considerably across repeated navigation experiments.

The evaluation was conducted entirely in simulation. A matched comparison against a conventional kinematic motion model would be required to isolate the contribution of Gaussian Process regression to the overall SLAM performance.

The NEES analysis evaluates positional consistency rather than the consistency of the complete robot and landmark state.

Potential extensions include adaptive noise estimation, improved landmark association, systematic motion model comparisons and validation on a physical mobile robot.

## Repository Structure

| Directory | Description |
|---|---|
| `src/ekf_slam_pkg/include/ekf_slam_pkg/` | EKF-SLAM implementation, robot interface, map and sensor processing |
| `src/ekf_slam_pkg/launch/` | ROS and Gazebo simulation configuration |
| `src/ekf_slam_pkg/myMLModel/` | Serialized Gaussian Process inference models |
| `src/ekf_slam_pkg/Scaler/` | Input and output scaling artifacts |
| `src/ekf_slam_pkg/` | Analysis scripts, experimental diagnostics and batch execution |
| `docs/assets/` | Original experimental figures and evaluation results |

## Software and Dependencies

| Software | Purpose |
|---|---|
| Python | Core implementation and experimental analysis |
| ROS 1 | Robotics middleware and sensor integration |
| Gazebo | Mobile robot simulation and ground truth |
| TurtleBot3 | Differential-drive robot platform |
| GPy | Gaussian Process regression |
| NumPy | Numerical computation |
| SciPy | Scientific computing |
| scikit-learn | DBSCAN clustering and data preprocessing |
| Matplotlib | Experimental visualization |
| Gmapping | Supporting simulation navigation stack |
| move_base | Navigation and trajectory execution |

## Build and Execution

The original implementation uses a ROS 1 Catkin workspace with Gazebo and the TurtleBot3 simulation packages.

The historical workflow builds the workspace using:

```bash
catkin_make
source devel/setup.bash
```

The simulation and EKF-SLAM implementation are launched using:

```bash
roslaunch ekf_slam_pkg run_slam.launch
```

The archived implementation contains machine-specific paths and historical serialized model artifacts. These may require adaptation before execution in a new environment.

The original motion model training datasets and Stage 1 training scripts are not included in this repository. The figures and numerical results presented above originate from the original academic studies and have not been independently reproduced from the current repository snapshot.

## Academic Context

| | |
|---|---|
| Program | MSc Robotics Engineering |
| Institution | UAS Technikum Wien, Vienna, Austria |
| Project | Specialization Studies I and II |
| Research Areas | Machine Learning, Probabilistic Robotics, Sensor Fusion and SLAM |

All experimental figures and numerical results presented in this README originate from the author's original academic specialization studies.

## References and Supporting Software

### Scientific References

- Rasmussen, C. E., and Williams, C. K. I. (2006). *Gaussian Processes for Machine Learning*. MIT Press.

- Thrun, S., Burgard, W., and Fox, D. (2005). *Probabilistic Robotics*. MIT Press.

### Supporting Software

- [ROS](https://www.ros.org/)
- [Gazebo](https://gazebosim.org/)
- [TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3)
- [GPy](https://github.com/SheffieldML/GPy)
- [NumPy](https://numpy.org/)
- [SciPy](https://scipy.org/)
- [scikit-learn](https://scikit-learn.org/)
- [Matplotlib](https://matplotlib.org/)
