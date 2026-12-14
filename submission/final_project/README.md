# Final project | TurtleBot3 sensor comparison

Replay the **recorded** Gazebo drives in the existing `prob_rob_labs` package. The reader uses ROS 2 Jazzy's MCAP storage plugin and Python bindings, the lab's normal message dependencies, NumPy and PyYAML. It opens the bag directly. No simulator, second workspace, live topics or separate bag player are used.

## Run

In a configured ROS 2 Jazzy workspace containing this checkout under `src/`, run these commands from the workspace root. The path limits package discovery to the Python lab package so a replay-only build can skip the separate course vision and custom message packages.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --paths src/*/prob_rob_labs
source install/setup.bash
ros2 launch prob_rob_labs final_project_launch.py
```

The launch evaluates all nine recordings. To select a single recording or write the full run to a fresh directory, use either command below.

```bash
ros2 run prob_rob_labs final_project "$(ros2 pkg prefix --share prob_rob_labs)/reference_ros_bag/demo"
ros2 run prob_rob_labs final_project --out "$(mktemp -d "$HOME/eskf-replay.XXXXXXXX")"
```

You can still supply a custom bag or collection as a positional path to `ros2 run` or with `bag:=/absolute/path` in the launch command.

## Recordings

The [reference bags](../../prob_rob_labs/src/final_project/reference_ros_bag/) contain selected topics from the earlier final-project Gazebo runs. The [manifest](../../prob_rob_labs/src/final_project/reference_ros_bag/recordings.csv) records the original trial, capture time, topic counts, and SHA-256 hashes for each original and repacked MCAP. Retained message payloads and timestamps are unchanged.

| Recording directories | Origin |
|---|---|
| `demo` | Project demo, figure eight |
| `figure8_a`, `figure8_b` | Two figure eights from the project trajectory runs |
| `lab5_a`, `lab5_b` | Two project recordings of a Lab 5 style sweep |
| `square_off_a`, `square_off_b` | Square trajectories with the wheel-slip plugin disabled |
| `square_slip_a`, `square_slip_b` | Square trajectories with wheel-slip compliance set to 0.5 |

The original vision-lab recordings lack several required topics. The bundled project recordings let the reader recompute the estimates from measurements. The simulator and trajectory driver are outside this offline replay.

## Outputs

Each drive writes to `~/eskf_lab_results/<drive>/`. A rerun replaces CSVs with the same names. Use `--out <directory>` with the run command to keep a second set. Each drive's `summary.csv` gives sample count, position RMSE in metres, heading RMSE in degrees and final position error in metres. Trace CSVs use simulation seconds, metres and radians. Import them directly in PlotJuggler. With Lab 6 present, the existing plotter also works from the repo root.

```bash
d="$HOME/eskf_lab_results/demo"
python3 submission/lab6_EKF_filter/plot_errors.py "$d/encimu_cv.csv" "$d/odom.csv" --out "$d"
```

The original plotter uses generic EKF labels. Identify the actual ESKF configuration in figure captions.

## What ran

The three inputs are wheel encoders, IMU (yaw rate and forward acceleration), and both. The `_cv` cases ignore commands. The `_cmd` cases also use the recorded velocity command for prediction. Stock `/odom` is a separate baseline. Neither it nor `/tb3/ground_truth/odom` enters a filter. The reference uses stationary IMU samples before the start marker and scores from start through end at 50 Hz in a common starting frame.

The reference demo should produce 1,358 samples and seven rows. The nominal fused case without commands has position RMSE 0.013642 m and heading RMSE 0.068871 degrees. The nine bags include physical slip settings recorded in Gazebo. This replay excludes the additional synthetic noise sweeps and live trajectory collection. Replaying a bag again does not add a trial.
