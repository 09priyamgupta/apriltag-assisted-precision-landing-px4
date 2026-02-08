# AprilTag-Based Precision Landing using PX4, ROS 2, and Gazebo

>Note: This work focuses on perception and trajectory-following evaluation.
The landing behavior is open-loop and does not implement closed-loop visual servoing.

## Overview
This repository implements a **vision-based precision landing framework** for a multirotor UAV using **AprilTags**, **PX4 Offboard control**, **ROS 2**, and **Gazebo (Ignition / gz)**.  
The system is designed as a **research- and simulation pipeline** with emphasis on **clear TF handling, modular design, reproducibility, and quantitative evaluation**.

The primary goals are:
- Robust AprilTag-based relative pose estimation
- Comparative evaluation of different search trajectories
- End-to-end logging and offline analysis
- A clean path toward real-world deployment

---

## System Assumptions & Scope
This work is evaluated entirely in simulation using PX4 SITL and Gazebo (Ignition).

The following assumptions are made:
- The AprilTag is static and rigidly attached to the ground
- Camera intrinsics are perfectly known and noise-free (simulation assumption)
- Lighting conditions are ideal (no motion blur or glare)
- No wind or external disturbances are applied
- Landing control is open-loop (trajectory-based), not closed-loop visual servoing

Out of Scope:
- Real-world sensor noise modeling
- State estimation fusion (EKF / VIO)
- Closed-loop visual landing controllers

---

## Block Diagram (System Architecture)


<div align="center">

```mermaid
flowchart TD
    A["PX4 SITL Gazebo Simulation"] --> B["Downward Camera Sensor"]
    B --> C["image_proc: Image Rectification"]
    C --> D["apriltag_ros: AprilTag Detection"]
    D --> E["TF Tree: (map, base_link, camera, AprilTag)"]
    E --> F["apriltag_relative_pose: Relative Pose Estimation"]
    F --> G["offboard_experiment_manager: Trajectory & Landing Logic"]
    G --> H["PX4 Offboard Control"]
    F --> I["tf_state_logger: CSV Logging"]
    I --> J["Offline Analysis: Metrics & Plots"]
    E --> K["tag_rviz_markers: RViz Visualization"]
```
</div>

### Data Flow Description

1. Gazebo simulates the UAV, camera, and AprilTag environment
2. The downward-facing monocular camera publishes raw images
3. `image_proc` rectifies images using camera intrinsics
4. `apriltag_ros` detects the tag and publishes:
   - AprilTag detections
   - TF from camera frame to tag frame
5. Static TF defines the transform between `base_link` and camera optical frame
6. TF chaining enables relative pose estimation:
   `tag36h11:0 → base_link`
7. The offboard experiment manager executes predefined trajectories
8. All states are logged to CSV for offline evaluation

---

## Key Features
- PX4 SITL + Gazebo integration
- AprilTag-based perception pipeline
- Multiple trajectory strategies (square, circle, spiral)
- TF-consistent relative pose estimation
- CSV-based logging for reproducibility
- Quantitative performance evaluation
- RViz-based visual debugging

---

## Repository Structure

```
apriltag_precision_landing/
├── launch/
│   ├── apriltag_pipeline.launch.py
│   └── landing.launch.py
├── apriltag_precision_landing/
│   ├── apriltag_relative_pose.py
│   ├── offboard_experiment_manager.py
│   ├── tf_state_logger.py
│   ├── tag_rviz_markers.py
│   └── utils/
│       ├── trajectories.py
│       ├── px4_commands.py
│       ├── offboard_helpers.py
│       └── metrics.py
├── analysis/
│   └── plot_tf_logs.py
├── models/
│   ├── apriltag_1000mm
│   └── x500_mono_cam_down
├── worlds/
│   └── apriltag_precision_landing.sdf
├── px4_logs/
├── apriltag_land.rviz
└── README.md
```

---

## Installation & Setup

### Gazebo Model and World Installation (Required)

This project uses **custom Gazebo models and a custom world**, which must be manually installed into the PX4 Gazebo directory.

Copy the following folders from this repository:

- `models/`
- `worlds/`

into your PX4 installation at:

```
PX4-Autopilot/Tools/simulation/gz/models
```

```
PX4-Autopilot/Tools/simulation/gz/worlds
```

### Example

From the repository root:

```bash
cp -r models/* ~/PX4-Autopilot/Tools/simulation/gz/models/
cp -r worlds/* ~/PX4-Autopilot/Tools/simulation/gz/worlds/
```

>*PX4 will not detect the AprilTag model or custom world unless these files are placed in the Gazebo search path shown above.*

---

## Key Parameters

### Perception Parameters

| Parameter | Value | Source |
|--------|------|-------|
| Tag family | 36h11 | apriltag_pipeline.launch.py |
| Tag size | 1.0 m | apriltag_pipeline.launch.py |
| Pose estimation | PnP | apriltag_ros |
| Image decimation | 2.0 | apriltag_ros |
| Detector threads | 2 | apriltag_ros |

### Logging Parameters

| Parameter | Value |
|--------|------|
| Logging rate | 10 Hz |
| Tag visibility timeout | 0.3 s |

---

## Coordinate Frames & TF Convention

| Frame | Description |
|-----|------------|
| `map` | Global ENU reference frame |
| `base_link` | UAV body frame |
| `camera_link/imager` | Camera optical frame |
| `tag36h11:0` | AprilTag reference frame |

TF sources:
- PX4 publishes `map → base_link`
- Static TF defines `base_link → camera_link`
- apriltag_ros publishes `camera_link → tag`
- TF chaining enables `map → tag` and `tag → base_link`

### Coordinate Convention Note

- Gazebo world frame is ENU
- ROS `map` frame is ENU
- PX4 internally operates in NED, but publishes ENU-transformed pose via ROS
- All logged and analyzed positions are expressed in ENU coordinates

Care must be taken when interpreting PX4 internal topics versus ROS topics.

---

## Gazebo World & Model Design

### World Configuration ([apriltag_precision_landing.sdf](/worlds/apriltag_precision_landing.sdf))
- Physics engine: ODE
- Simulation rate: 250 Hz
- Gravity: 9.8 m/s²
- ENU world frame (aligned with ROS)
- Flat ground plane (500 × 500 m)

The AprilTag model is included as a static object at the world origin.

### AprilTag Model ([apriltag_1000mm](/models/apriltag_1000mm/model.sdf))
- Static model
- Physical collision box for realism
- Visual size: 1.25 m × 1.25 m
- Texture-mapped using tag36h11 ID 0
- Designed to match perception size parameter

### UAV Model ([x500_mono_cam_down](/models/x500_mono_cam_down/model.sdf))
- PX4 x500 base model
- Downward-facing monocular camera
- Camera mounted with fixed joint
- Optical frame aligned for AprilTag detection

<div align="center">

![Gazebo World](/images/gz_world.png)

</div>

---

## TF Tree Validation

<div align="center">

![TF Tree](/images/tf_tree.png)

</div>

The following TF relationships are critical for correct operation:

- `map → base_link` (from PX4)
- `base_link → x500_mono_cam_down_0/camera_link/imager` (static TF)
- `x500_mono_cam_down_0/camera_link/imager → tag36h11:0` (apriltag_ros)

Correct chaining enables:
- Tag pose in map frame
- Drone pose relative to tag frame

Validation steps:
- `ros2 run tf2_tools view_frames`
- RViz visualization of frames
- Consistency between TF pose and RViz markers

![RViz analysis](/images/rviz_analysis.png)

---

## Launch Files

### [apriltag_pipeline.launch.py](/launch/apriltag_pipeline.launch.py)
Runs the **perception pipeline** using a composable node container:
- `image_proc::RectifyNode`
- `apriltag_ros::AprilTagNode`

Responsibilities:
- Camera image rectification
- AprilTag detection
- Tag TF publication

---

### [landing.launch.py](/launch/landing.launch.py)
Main experiment orchestration launch file.

Launches:
- Static camera TF
- AprilTag perception pipeline
- Offboard experiment manager
- Relative pose node
- TF state logger
- RViz visualization
- Automatic ROS shutdown on experiment completion

Launch arguments:
- `trajectory_type`: square | circle | spiral
- `flight_speed`: speed scaling factor
- `target_altitude`: flight altitude (m)
- `waypoint_threshold`: XY waypoint tolerance (m)

---

## Core ROS 2 Nodes

### [apriltag_relative_pose.py](/apriltag_precision_landing/apriltag_relative_pose.py)
Computes the **relative pose of the UAV with respect to the AprilTag** using TF lookups.

Published topics:
- `/landing/relative_pose_drone`
- `/landing/tag_visible_flag`
- `/landing/tag_pose_map`

Design choices:
- Tag visibility timeout: 0.3 s
- Relative pose suppressed if tag is lost

---

### [offboard_experiment_manager.py](/apriltag_precision_landing/offboard_experiment_manager.py)
Implements **high-level experiment logic**:
- Takeoff
- Trajectory execution
- Tag monitoring
- Landing trigger

This node is the main extension point for:
- State machines
- Closed-loop landing controllers
- Adaptive behaviors

---

### [tf_state_logger.py](/apriltag_precision_landing/tf_state_logger.py)
Provides **debugging and evaluation logging**.

Logs at 10 Hz:
- Drone position (NED and ENU)
- Relative pose (drone → tag)
- AprilTag pose in map frame
- Tag visibility flag

Outputs CSV files for offline analysis.

---

### [tag_rviz_markers.py](/apriltag_precision_landing/tag_rviz_markers.py)
Publishes RViz markers:
- Yellow cube: AprilTag
- Red sphere: Drone estimate

Used for TF validation and visual debugging.

---

## Trajectory Generation

Defined in [utils/trajectories.py](/apriltag_precision_landing/utils/trajectories.py).

| Trajectory | Characteristics |
|----------|----------------|
| Square | Sharp turns, higher transient error |
| Circle | Smooth motion, stable tracking |
| Spiral | Expanding search, best detection robustness |

---

## Running the Simulation

Terminal 1 – DDS Agent:
```
cd ~/PX4-Autopilot
```

```
MicroXRCEAgent udp4 -p 8888
```

Terminal 2 – PX4 SITL:
```
cd ~/PX4-Autopilot
```

```
export PX4_GZ_WORLD=apriltag_precision_landing
```

```
make px4_sitl gz_x500_mono_cam_down
```

Terminal 3 – QGroundControl:
```
qgroundcontrol
```

Terminal 4 – ROS–Gazebo Bridge:
```
cd ~/px4_ros2_ws
```

```
ros2 launch px4_gz_bridge start_bridges.launch.py
```

Terminal 5 – RViz:
```
rviz2
```

Terminal 6 – Precision Landing Stack:
```
cd ~/px4_ros2_ws
```

```
ros2 launch apriltag_precision_landing landing.launch.py
```

---

## Data Logging & Analysis

Run:
```
cd ~/px4_ros2_ws/src/apriltag_precision_landing
```

```
python3 analysis/plot_tf_logs.py
```

Metrics:
- Landing error (XY distance)
- Tracking RMSE (x, y, z)
- AprilTag position stability

---

## Experimental Results & Trajectory Comparison

### Evaluation Setup

All trajectories were executed at a fixed target altitude of **3.0 m** using PX4 Offboard mode.
The AprilTag was placed at a fixed position in the Gazebo world frame.

For each trajectory, the following data were recorded:
- UAV position in NED and ENU frames
- Relative pose of the UAV with respect to the AprilTag
- AprilTag pose in the map frame
- Tag visibility flag

All data were logged at **10 Hz** using the [tf_state_logger](/apriltag_precision_landing/tf_state_logger.py) node and analyzed offline using
the provided Python scripts.

### Trajectory-Level Results

#### Square Trajectory

The square trajectory consists of sharp 90° turns around the target area.
While this trajectory provides structured coverage, it introduces abrupt
yaw and lateral velocity changes.

<div align="center">

![Square Trajectory — 3D Comparison](images/trajectory_comparison_square.png)

</div>

**Observations:**
- Frequent oscillations in the relative pose estimate
- Temporary AprilTag loss during cornering
- Higher sensitivity to yaw changes

<div align="center">

![Square Trajectory — Landing Error](images/landing_error_square.png)

</div>

The landing error shows noticeable fluctuations, indicating unstable tracking
during aggressive maneuvering.

<div align="center">

![Square Trajectory — Altitude Profile](images/altitude_square.png)

</div>

The altitude remains well-regulated around the target value, confirming that
performance degradation is primarily perception-related rather than altitude control-related.


#### Circular Trajectory

The circular trajectory maintains a constant curvature and smooth yaw rate,
which significantly improves AprilTag observability.

<div align="center">

![Circular Trajectory — 3D Comparison](images/trajectory_comparison_circle.png)

</div>

**Observations:**
- More stable relative pose estimates
- Reduced tag loss compared to square trajectory
- Improved consistency in tag map position estimates

<div align="center">

![Circular Trajectory — Landing Error](images/landing_error_circle.png)

</div>

The landing error converges more smoothly and remains bounded,
indicating improved tracking stability.

<div align="center">

![Circular Trajectory — Altitude Profile](images/altitude_circle.png)

</div>

Altitude tracking remains stable throughout the experiment,
demonstrating effective decoupling between lateral motion and vertical control.

#### Spiral Trajectory

The spiral trajectory gradually expands the search radius while maintaining
smooth motion and continuous tag visibility.

<div align="center">

![Spiral Trajectory — 3D Comparison](images/trajectory_comparison_spiral.png)

</div>

**Observations:**
- Continuous AprilTag visibility for most of the trajectory
- Lowest relative pose noise
- Smooth convergence toward the target

<div align="center">

![Spiral Trajectory — Landing Error](images/landing_error_spiral.png)

</div>

The landing error demonstrates consistent convergence behavior,
with minimal oscillations compared to other trajectories.

<div align="center">

![Spiral Trajectory — Altitude Profile](images/altitude_spiral.png)

</div>

Altitude tracking remains highly stable, even during extended trajectory execution.

### Quantitative Metrics Summary

This section reports numerical performance metrics computed from logged
TF and pose data using the offline analysis pipeline.

The following metrics are evaluated:
- **Landing Error**: Final XY Euclidean distance between UAV and AprilTag
- **Tracking RMSE**: Root Mean Square Error of relative pose (drone w.r.t tag)
- **AprilTag Stability**: Standard deviation of tag position in map frame

All metrics are computed after data cleaning and NaN removal.

| Trajectory | Landing Error (m) | RMSE X (m) | RMSE Y (m) | RMSE Z (m) |
|----------|------------------|-----------|-----------|-----------|
| Square   | 0.907            | 1.774     | 1.315     | 2.863     |
| Circle   | 0.268            | 0.626     | 0.655     | 2.574     |
| Spiral   | 0.178            | 0.654     | 0.633     | 2.840     |


The following screenshots show the raw console output generated by the
offline analysis script for each trajectory.

<div align="center">

![Square Trajectory Metrics](images/metrics_log_square.png)
Square Trajectory Metrics

![Circular Trajectory Metrics](images/metrics_log_circle.png)
Circular Trajectory Metrics

![Spiral Trajectory Metrics](images/metrics_log_spiral.png)
Spiral Trajectory Metrics

</div>

### Discussion & Interpretation

The experimental results highlight the strong coupling between trajectory
smoothness and perception stability.

Square trajectories introduce abrupt attitude changes that degrade
AprilTag detection reliability.

Circular trajectories improve stability but still limit search coverage.

Spiral trajectories provide the best trade-off between:
- Search area coverage
- Continuous tag observability
- Stable relative pose estimation

Quantitatively, the spiral trajectory achieves the lowest landing error,
confirming superior convergence behavior.

While RMSE values along the Z-axis remain high across all trajectories,
this is attributed to altitude changes during flight and does not impact
lateral landing accuracy.

Overall, numerical metrics strongly support the qualitative observations
from trajectory visualizations.

These findings motivate the use of spiral or curvature-continuous trajectories
as a baseline strategy for vision-based precision landing.

### Observed Failure Modes

- Temporary AprilTag loss during aggressive yaw changes (square trajectory)
- Increased pose noise at larger tag–camera distances
- Occasional TF lookup delays during startup (resolved after steady-state)
- **Temporary AprilTag loss during takeoff and final landing phase**:
  The AprilTag is not consistently detected below or above certain altitude thresholds.
  During takeoff, the tag may be outside the effective camera field-of-view or partially
  occluded due to proximity. During landing, extreme scale changes and perspective
  distortion reduce reliable corner detection, leading to temporary loss of visual tracking.

These behaviors motivate smoother trajectories and spiral-based search strategies.

### Conclusion: 
**Spiral trajectories provide the best trade-off between search coverage and landing precision.**

---

## Limitations
- No closed-loop landing controller
- No sensor fusion or filtering
- Simulation-only validation

---

## Reproducibility Checklist

To reproduce results:
- Use PX4 SITL (same commit/version)
- Copy models/worlds to PX4 Gazebo directory
- Run simulation with fixed launch arguments
- Use identical logging configuration
- Analyze CSV logs using provided scripts

---

## Design Rationale

- AprilTags were chosen for deterministic pose estimation
- Open-loop trajectories simplify analysis
- CSV-based logging enables offline reproducibility
- Spiral trajectory chosen for perception robustness

---

## Future Work
- Kalman filtering of tag pose
- Closed-loop precision landing controller
- Adaptive trajectory selection
- Multi-tag landing
- Real-world flight experiments
- Multi-scale or adaptive AprilTag detection to improve observability across altitude ranges

---

## License
MIT

---

## Author
Priyam Gupta
