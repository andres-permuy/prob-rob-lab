# Final Project: Error-State Kalman Filter with Sensor Combo Comparison

The final project compares wheel encoders, an IMU, and both sensors together on nine prerecorded TurtleBot3 drives. Each sensor combination runs twice, once with velocity commands in the prediction and once without them. Stock odometry provides a seventh estimate. All seven estimates are evaluated against the same Gazebo ground truth.

[View the results](figures/nominal_replay.pdf) · [Download the summary](data/nominal_replay.csv) · [Download the CSV archive](data/replay_results.zip)

---

## Main Components

| Component | Description |
|---|---|
| [final_project_launch.py](../../prob_rob_labs/launch/final_project_launch.py) | Starts the experiment with the bundled recordings or a selected bag. |
| [final_project.yaml](../../prob_rob_labs/config/final_project.yaml) | Defines sensor combinations, robot geometry, initialization, noise settings, and timing. |
| [automated_eval.py](../../prob_rob_labs/src/final_project/automated_eval.py) | Parses replay options, calls the study for each bag, and writes the results. |
| [replay_study.py](../../prob_rob_labs/src/final_project/replay_study.py) | Initializes and calibrates filters, replays events on a shared clock, and scores the estimates. |
| [eskf_and_data.py](../../prob_rob_labs/src/final_project/eskf_and_data.py) | Implements the active ESKF, including motion prediction and the wheel and IMU measurement updates. |
| [ros_sensor_helper.py](../../prob_rob_labs/src/final_project/ros_sensor_helper.py) | Reads MCAP bags and decodes ROS 2 messages into timed events and reference poses. |
| [report.py](../../prob_rob_labs/src/final_project/report.py) | Combines the current summaries, archives the traces, and draws the five report figures. |
| [reference_ros_bag/](../../prob_rob_labs/src/final_project/reference_ros_bag/) | Contains an MCAP and its metadata for each recorded drive. |

---

## Build and Run

Use the course ROS 2 Jazzy environment with colcon, the ROS 2 MCAP storage plugin, `rosbag2_py`, the standard message packages, NumPy, PyYAML, and Matplotlib. The [package manifest](../../prob_rob_labs/package.xml) lists the dependencies. For a course machine missing Matplotlib, install `python3-matplotlib`.

From the workspace root, build the Python lab package and run the experiment in one terminal. The commands assume the checkout is at `src/prob_rob_labs_ros_2/`; adjust the build path if your checkout has a different name.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --paths src/prob_rob_labs_ros_2/prob_rob_labs
source install/setup.bash
ros2 launch prob_rob_labs final_project_launch.py
```

The launch reads the bags directly. Leave Gazebo, RViz, and `ros2 bag play` closed. The plots render without a display. The final lines print the absolute output paths and the completion count.

```text
Complete    9 drives, 63 comparisons, 5 figures
```

---

## Package Structure

The [launch file](../../prob_rob_labs/launch/final_project_launch.py) and [configuration](../../prob_rob_labs/config/final_project.yaml) use the existing lab package. The [Python modules and input bags](../../prob_rob_labs/src/final_project/) stay together under `prob_rob_labs/src/final_project/`. This submission directory holds the project guide and the generated results.

### Generated Data

By default, both `ros2 launch prob_rob_labs final_project_launch.py` and `ros2 run prob_rob_labs final_project` write to this checkout's `submission/final_project/` directory. You can start either command from any directory after sourcing the workspace.

| Output | Contents |
|---|---|
| [data/nominal_replay.csv](data/nominal_replay.csv) | One row per recording and estimator. Nine drives × seven estimates give 63 comparisons. |
| [data/replay_results.zip](data/replay_results.zip) | Seven traces and one summary per drive, for a total of 72 CSV files. |
| `data/runs/<drive>/` | Unpacked copies for inspecting a run or importing traces into PlotJuggler. |
| [figures/](figures/) | Five vector PDFs generated from the same replay. |

A complete default run regenerates the summary, archive, and five PDFs. The individual CSVs are written as each drive finishes. If a run stops early, the previous report files may still be present. Check for the completion line before using them.

### Report Figures

| Figure | What to look for |
|---|---|
| [Trajectories](figures/trajectories.pdf) | The left panel uses a wider scale to show IMU-only drift on the demo figure eight. |
| [Errors](figures/errors.pdf) | Position and heading errors over the same drive. The IMU-only panel uses metres. The other position panels use millimetres. |
| [Uncertainty](figures/uncertainty.pdf) | Signed x and y errors against the fused filter's ±3σ bands without commands. |
| [Wheel slip](figures/square_slip.pdf) | The second square drive with slip enabled and the position RMSE of both repeats at each slip setting. |
| [All recordings](figures/nominal_replay.pdf) | Position and heading RMSE for every configuration. Teal marks the lowest error per drive. |

### Reading the CSVs

Each `summary.csv` reports the sample count, position RMSE in metres, heading RMSE in degrees, and final position error in metres. For example, the bundled `demo` recording has 1,358 samples per estimate with the supplied settings. Check the `encimu_cv` row in the [summary](data/nominal_replay.csv) for a position RMSE of 0.013642 m and a heading RMSE of 0.068871°.

| Trace columns | Meaning |
|---|---|
| `t` | Simulation time in seconds. Subtract the first value for elapsed time. |
| `x, y, theta` and `gx, gy, gtheta` | Estimated and ground-truth poses in the starting frame, in metres and radians. |
| `ex, ey, epos, etheta` | Signed coordinate errors, position error magnitude, and wrapped heading error. Heading error is in radians. |
| `sx, sy, sth` | Estimated standard deviations in metres and radians. Stock odometry has no filter covariance, so these fields contain `NaN`. |

---

## Architecture

```mermaid
flowchart TD
    B[Recorded drive] --> I[Wheel and IMU measurements]
    B --> C[Velocity commands]
    B --> O[Stock odometry]
    B --> G[Gazebo ground truth]
    I --> A[Three filters without commands]
    I --> D[Three filters with commands]
    C --> D
    A --> E[Compare poses at 50 Hz]
    D --> E
    O --> E
    G --> E
    E --> F[Per-drive CSVs]
    F --> R[Summary, archive and figures]
```

The replay uses `/trajectory/status` to separate stationary calibration from the scored motion. Each filter starts with its own state and covariance. The dispatcher processes measurements in timestamp order and samples every configuration on a common clock.

| Measurements | Without `/cmd_vel` | With `/cmd_vel` |
|---|---|---|
| Wheel angular velocities from `/joint_states` | `enc_cv` | `enc_cmd` |
| Yaw rate and forward acceleration from `/imu` | `imu_cv` | `imu_cmd` |
| Both measurement sources | `encimu_cv` | `encimu_cmd` |

The `_cv` predictor propagates speed using the estimated acceleration. The `_cmd` predictor also models the response to the requested speed and turn rate. The two predictors use different process noise settings. The filter never consumes `/odom` or `/tb3/ground_truth/odom`.

### Reference Recordings

| Recording | Trajectory |
|---|---|
| `demo`, `figure8_a`, `figure8_b` | Three figure-eight recordings. The demo supplies the first three figures. |
| `lab5_a`, `lab5_b` | Two final-project drives using the Lab 5 sweep pattern. |
| `square_off_a`, `square_off_b` | Two square drives with the wheel-slip plugin disabled. |
| `square_slip_a`, `square_slip_b` | Two square drives with wheel-slip compliance set to 0.5. |

The [recording manifest](../../prob_rob_labs/src/final_project/reference_ros_bag/recordings.csv) lists the original final-project Gazebo trial IDs, retained topic counts, and file hashes. These recordings came from the final project. The two Lab 5 sweeps reuse the earlier trajectory pattern. Replaying a bag repeats the comparison on the same recorded sensor noise. It does not add an independent trial. All nine recordings use the same nominal IMU noise scale; the recorded comparisons do not constitute an independent sensor-noise sweep.

---

## Custom Launch Options

### Run One Recording

Use an absolute bag directory containing `metadata.yaml` and its MCAP. The example writes the eight demo CSVs to `data/runs/demo/` and leaves the combined results and figures alone.

```bash
bags="$(ros2 pkg prefix --share prob_rob_labs)/reference_ros_bag"
ros2 launch prob_rob_labs final_project_launch.py bag:="$bags/demo"
```

### Export CSVs to a Separate Directory

Use the executable with `--out` to export per-drive CSVs without replacing the submission. It reads the installed YAML settings; rebuild and source the workspace after changing the configuration. Omit the bag path to process the nine bundled recordings. To supply another bag or collection, put its absolute path before `--out`.

```bash
out=$(mktemp -d "$HOME/eskf-replay.XXXXXXXX")
ros2 run prob_rob_labs final_project --out "$out"
```

The result is `$out/<drive>/` for each selected recording. This mode skips the combined summary, ZIP, and PDFs.

### Optional Lab 6 Error Plots

From the repository root, use the [Lab 6 plotter](../lab6_EKF_filter/plot_errors.py) on two traces from a default run. Its labels are generic, so identify the selected configuration in the caption. Write these optional plots outside the submission figures directory.

```bash
d="submission/final_project/data/runs/demo"
python3 submission/lab6_EKF_filter/plot_errors.py "$d/encimu_cv.csv" "$d/odom.csv" --out /tmp/final-project-lab6-plots
```

---

> ## Important Notes
>
> - Rebuild and source the workspace after changing installed files or adding recordings.
> - The default output requires a source checkout. A standalone install or an ambiguous workspace requires an explicit `--out` path.
> - The replay leaves the source bags, report text, and videos untouched.
> - The bag reader follows Lab 4 Assignment 9. The command response and encoder model draw on Lab 4 odometry. AI tools contributed to the original estimator prototype, replay timing and scoring, ROS input handling, verification, report graphics, and the recent code reorganization. ChatGPT also assisted with reviewing and editing the README documentation. The provenance and permissibility of retained core code remain subject to clarification.