# Probabilistic Robotics Labs

This repository contains our ROS 2 labs and final project for Columbia University's EEME E6911, Probabilistic Robotics. It extends [Professor Ilija Hadzic's course repository](https://github.com/ihadzic/prob_rob_labs_ros_2).

The **[TurtleBot3 final project](submission/final_project/README.md)** compares six Error-State Kalman Filter (ESKF) configurations with stock odometry. One launch replays all nine recorded Gazebo drives and regenerates the [results](submission/final_project/data/nominal_replay.csv) and [figures](submission/final_project/figures/).

---
## Final Report:

[Final Report](/src/prob_rob_labs_ros_2/submission/final_project/ESKF_Final_Project_Overleaf.pdf)

/src/prob_rob_labs_ros_2/submission/final_project/ESKF_Final_Project_Overleaf.pdf


## Main Components

| Component | Description |
|---|---|
| [prob_rob_labs](prob_rob_labs/) | Python package containing the lab nodes, launch files, configuration, and final-project replay. |
| [final_project](prob_rob_labs/src/final_project/) | ESKF, recorded inputs, automated evaluation, and report graphics. |
| [prob_rob_msgs](prob_rob_msgs/) | Custom ROS 2 messages used for landmark detection. |
| [vision](vision/) | Color filtering and feature detection used by the vision labs. |
| [models](models/) | Gazebo simulation assets. |
| [tools](tools/) | Course workspace setup scripts, node templates, and submission utilities. |
| [submission](submission/) | Reports, recorded evidence, and experimental results by assignment. |

---

## Final Project Quick Start

Use the course environment with ROS 2 Jazzy, colcon, MCAP support, NumPy, PyYAML, and Matplotlib. From the workspace root, build the Python package and run the replay in one terminal. This assumes the checkout is at `src/prob_rob_labs_ros_2/`; adjust the build path if needed.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --paths src/prob_rob_labs_ros_2/prob_rob_labs
source install/setup.bash
ros2 launch prob_rob_labs final_project_launch.py
```

A complete run writes the combined CSV and [trace archive](submission/final_project/data/replay_results.zip) to `submission/final_project/data/` and five PDFs to `submission/final_project/figures/`. Check for `Complete    9 drives, 63 comparisons, 5 figures` before using the outputs. Start with the [position and heading comparison](submission/final_project/figures/nominal_replay.pdf) to see all 63 results.

See [Custom Launch Options](submission/final_project/README.md#custom-launch-options) to replay one bag or export CSVs to a separate directory. AI usage is documented in the [final-project README](submission/final_project/README.md#important-notes); ChatGPT also assisted with reviewing and editing these README instructions.

---

## Documentation

| Assignment | Report or instructions | Submission |
|---|---|---|
| Final Project · ESKF Sensor Fusion | [Experiment guide](submission/final_project/README.md) | [Results](submission/final_project/) |
| Lab 6 · EKF Localization | [Report](submission/lab6_EKF_filter/Lab_6__EKF_Localization___Filter.pdf) | [Files](submission/lab6_EKF_filter/) |
| Lab 5 · Landmark Measurements | [Report](submission/lab5_EKF_vision/Lab__5__EKF_Localization___Vision.pdf) | [Files](submission/lab5_EKF_vision/) |
| Lab 4 · Odometry | [Report](submission/lab4_Odometry/Lab4_Odometry_Report.pdf) | [Files](submission/lab4_Odometry/) |
| Lab 3 · Bayes Filter | [Instructions](submission/lab3_Bayes_Filter/START_HERE.txt) | [Files](submission/lab3_Bayes_Filter/) |
| Lab 2 · ROS Nodes and Simulation Models | [Report](submission/lab2_hw3214/report/lab2_report.pdf) | [Files](submission/lab2_hw3214/) |

---

## Live Lab Setup

The live labs use Gazebo and the TurtleBot3 Waffle Pi. The course [home setup](tools/setup_home_workstation) and [lab setup](tools/setup_lab_workstation) scripts configure the workspace aliases. For a new course workspace, build the supporting packages before the Python nodes.

```bash
source ~/.bashrc
cc_prebuild
cc_build
source "$MY_WORKSPACE/install/setup.bash"
```

Run the lab commands below from the repository root in separate sourced terminals. After changing Python entry points or installed files, run `cc_build` and source the workspace again.

<details>
<summary><strong>Lab 5 · EKF Localization and Vision</strong></summary>

Lab 5 implements camera-based landmark measurements, ground-truth error evaluation, and an empirical measurement-variance model.

| Assignment | Implementation and result |
|---|---|
| **1. Landmark pixel geometry** | [`landmark_measurement.py`](prob_rob_labs/src/lab5_vision/landmark_measurement.py) calculates pixel height and horizontal center. Checked with example corner points. |
| **2. Distance and bearing** | [`landmark_distance_bearing.py`](prob_rob_labs/src/lab5_vision/landmark_distance_bearing.py) uses Assignment 1 geometry and camera calibration to publish distance and bearing. Visibility checks and live simulation tests are complete. |
| **3. Measurement error** | [`landmark_measurement_error.py`](prob_rob_labs/src/lab5_vision/landmark_measurement_error.py) compares synchronized measurements with camera-frame ground truth and publishes signed errors. Recorded-motion replay is complete. |
| **4. Measurement variance** | [`landmark_measurement_variance.py`](prob_rob_labs/src/lab5_vision/landmark_measurement_variance.py) evaluates the fitted variance model. The Assignment 3 node calls this function and publishes its outputs. We verified the model by replaying the recorded trajectory. |

### Submission Evidence

All Lab 5 evidence is under [`submission/lab5_EKF_vision/`](submission/lab5_EKF_vision/).

- **Assignment 2** · Corrected [measurement bag](submission/lab5_EKF_vision/assignment2/data/vision_test_02/), [PlotJuggler figure](submission/lab5_EKF_vision/assignment2/figures/lab5_assignment2_test2.png), and [video](submission/lab5_EKF_vision/assignment2/video/lab5_assignment2_test2.mp4). The initial run is retained in the same assignment directory.
- **Assignment 3** · [measurement/error bag](submission/lab5_EKF_vision/assignment3/data/error_replay_01/), [error plots and ROS graph](submission/lab5_EKF_vision/assignment3/figures/), and [video](submission/lab5_EKF_vision/assignment3/videos/lab5_assignment3.mp4).
- **Assignment 4** · [trajectory collection bag](submission/lab5_EKF_vision/assignment4/data/variance_test_01/), [variance-model replay bag](submission/lab5_EKF_vision/assignment4/data/variance_model_replay_02/), [collection plot](submission/lab5_EKF_vision/assignment4/figures/lab5_a4.png), [variance-output plot](submission/lab5_EKF_vision/assignment4/figures/variance.png), and [video](submission/lab5_EKF_vision/assignment4/videos/lab5_a4.mp4).

### Live Measurements and Evaluation

Launch the landmark world and its vision pipeline.

```bash
ros2 launch prob_rob_labs turtlebot3_among_landmarks_launch.py
```

Start the Assignment 2 measurement node.

```bash
ros2 run prob_rob_labs landmark_distance_bearing --ros-args \
  -p use_sim_time:=true \
  -p landmark_color:=cyan \
  -p landmark_height:=0.5 \
  -p edge_margin_px:=5.0
```

Start the Assignment 3 evaluation node, which also publishes Assignment 4 variances.

```bash
ros2 run prob_rob_labs landmark_measurement_error --ros-args \
  -p use_sim_time:=true \
  -p landmark_color:=cyan
```

The measurement node reads `/camera/camera_info` and `/vision_cyan/corners`. Its measurement topic and the evaluator outputs use `Vector3Stamped` as scalar-pair messages.

| Topic | `vector.x` | `vector.y` |
|---|---|---|
| `/vision_cyan/measurement` | Measured distance (m) | Measured bearing (rad, positive left) |
| `/vision_cyan/evaluation/measurement` | Matched distance (m) | Matched bearing (rad) |
| `/vision_cyan/evaluation/error` | Signed distance error (m) | Signed bearing error (rad) |
| `/vision_cyan/evaluation/variance` | Distance variance (m²) | Bearing variance (rad²) |

All four topics preserve the source measurement timestamp and camera frame. The nodes leave `vector.z` unused. The evaluator uses ground-truth robot pose and the fixed camera mounting transform. The variance function uses measured distance, with `distance_variance = 1.6e-4 * distance**2` and `bearing_variance = 1.0e-6`.

For manual steering, launch the GUI and select `/cmd_vel` with **Stamped** enabled.

```bash
ros2 run rqt_robot_steering rqt_robot_steering --ros-args -p use_sim_time:=true
```

The [collection helper](prob_rob_labs/src/lab5_vision/collect_variance_data.py) reproduces the automated cyan-landmark trajectory. With the live nodes and a bag recorder running, launch it instead of the steering GUI.

```bash
python3 prob_rob_labs/src/lab5_vision/collect_variance_data.py \
  --ros-args -p use_sim_time:=true
```

### Replay the Completed Assignment 4 Run

Start the evaluation node above and PlotJuggler. Leave Gazebo, the Assignment 2 node, and command publishers closed. Replay only the original input topics so previously recorded evaluation outputs do not mix with the updated node's outputs.

```bash
ros2 bag play \
  submission/lab5_EKF_vision/assignment4/data/variance_test_01 \
  --rate 2.0 \
  --topics \
  /clock \
  /tf_static \
  /tb3/ground_truth/pose \
  /vision_cyan/measurement
```

The bag provides `/clock`. The node evaluates the previously fitted variance model during replay.

### Visualization

Launch PlotJuggler in its own sourced terminal.

```bash
ros2 run plotjuggler plotjuggler
```

Use the ROS2 Topic Subscriber to graph the measurement, error, or variance fields listed above. For the variance replay, use a 1000-second buffer, automatic horizontal limits, and vertical limits of **0–0.020 m²** for distance variance and **0–0.000002 rad²** for bearing variance.

Open RViz for live image visualization.

```bash
rviz2 --ros-args -p use_sim_time:=true
```

Add an Image display for `/vision_cyan/image_raw`.

</details>

<details>
<summary><strong>Lab 6 · EKF Localization and Filtering</strong></summary>

Landmark-based Extended Kalman Filter localization for the TurtleBot3 in the *Among Landmarks* world.
The filter predicts with the arc-motion model driven by `/odom` velocities and corrects with
distance/bearing measurements to the colored landmarks produced by the Lab 5 vision pipeline.

### Implementation

| Assignment | Implementation |
|---|---|
| 1. Map file + node skeleton | `prob_rob_labs/config/landmarks.yaml` (color → x, y, height, radius), loaded from the `map_file` parameter |
| 2. Vision for all landmarks | One shared callback for every color (`functools.partial`), reusing `lab5_vision` geometry and variance functions |
| 3. EKF node | `prob_rob_labs/src/lab6_ekf_filter/ekf_localization.py`, publishes `/ekf_pose` (`PoseWithCovarianceStamped`, `map` frame) |
| 4. Error vs. ground truth | `prob_rob_labs/src/lab6_ekf_filter/ekf_pose_error.py`, publishes `/ekf_error/*` |
| 5. `map`→`odom` transform | `prob_rob_labs/src/lab6_ekf_filter/map_odom_tf.py`, broadcasts at 30 Hz |

[Report source](lab6_report/lab6_report.tex)

### Design Notes

- **State** · Pose of `base_link` in `map`, `[x, y, theta]`, with 3x3 covariance.
- **Asynchronous data** · The state carries its own timestamp. The first valid measurement only sets the time
  reference. Odometry messages run prediction only. A measurement runs prediction over its elapsed time, then the
  innovation step. Negative elapsed time (late samples) is discarded.
- **Zero angular velocity** · Below `eps` the motion model switches to straight-line motion.
- **Frames** · The measurement is in `camera_rgb_frame`. The predicted base pose is transformed to the camera pose
  (offset read from TF), and the Jacobian is chained back to the base pose.
- **Measurement noise** · From the Lab 5 empirical model (`landmark_measurement_variance`), with optional
  scale factors `q_scale_d` and `q_scale_theta`.
- **Measurement filtering** · Same rules as Lab 5 (detections touching the image edge or with the wrong
  aspect ratio are dropped).
- **Transform tree** · `/ekf_pose_corrected` is published only after a measurement update. `map_odom_tf` uses it to
  recompute `map`→`odom` so the transform changes only when a measurement is fused.

### Running

```bash
# Gazebo must be able to find the landmark models
export GZ_SIM_RESOURCE_PATH="$PWD/models/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export TURTLEBOT3_MODEL=waffle_pi

# Terminal 1 starts Gazebo, the vision processors, and ground-truth publishers
ros2 launch prob_rob_labs turtlebot3_among_landmarks_launch.py

# Terminal 2 starts the filter, error node, and transform publishers
ros2 launch prob_rob_labs lab6_ekf_launch.py

# Terminal 3 drives the robot using TwistStamped on /cmd_vel
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p speed:=0.2 -p turn:=0.5
```

Launch arguments include `map_file`, `enable_updates` (`false` = odometry-only dead reckoning, useful for comparison),
`csv_path` (log errors to CSV), `start_vision` (set `true` only if the vision pipeline is not already running).

### Topics

| Topic | Type | Description |
|---|---|---|
| `/ekf_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Filter estimate (prediction and correction) |
| `/ekf_pose_corrected` | `geometry_msgs/PoseWithCovarianceStamped` | Published only after a measurement update |
| `/ekf_error/{x,y,position,theta}` | `std_msgs/Float64` | Error versus `/tb3/ground_truth/pose` |
| `/ekf_error/sigma_{x,y,theta}` | `std_msgs/Float64` | 1-sigma values from the filter covariance |
| `/tf` | `tf2_msgs/TFMessage` | `map`→`odom` at 30 Hz |

### Tunable Parameters (`ekf_localization`)

`alphas` (motion noise), `eps`, `initial_pose`, `initial_std`, `q_scale_d`, `q_scale_theta`, `edge_margin`,
`min_points`, `enable_updates`.

</details>

---

> ## Important Notes
>
> - The final project reads [bundled ROS 2 recordings](prob_rob_labs/src/final_project/reference_ros_bag/). It runs without a live simulator or a separate bag player.
> - Keep installable code under `prob_rob_labs/src/` and assignment evidence under `submission/`.
> - Follow the course templates, keep assignment calculations separate from the ROS interfaces, and retain the earlier submissions.