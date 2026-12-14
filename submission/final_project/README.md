# Final project | TurtleBot3 sensor comparison

Replay the **recorded** Gazebo drives in the existing `prob_rob_labs` package. The reader uses ROS 2 Jazzy's MCAP storage plugin and Python bindings, the lab's normal message dependencies, NumPy and PyYAML. It opens the bag directly. No simulator, second workspace, live topics or separate bag player are used.

## Run

From a sourced lab workspace, with the recordings extracted to `~/eskf-lab-kit/lab_replay`, run the demo first.

```bash
ros2 run prob_rob_labs final_project ~/eskf-lab-kit/lab_replay/demo
```

To run all nine drives, use the parent folder.

```bash
ros2 launch prob_rob_labs final_project_launch.py bag:="$HOME/eskf-lab-kit/lab_replay"
```

Each drive writes to `~/eskf_lab_results/<drive>/`. A rerun replaces CSVs with the same names. Use `--out <directory>` with the run command to keep a second set. Each drive's `summary.csv` gives sample count, position RMSE in metres, heading RMSE in degrees and final position error in metres. Trace CSVs use simulation seconds, metres and radians. Import them directly in PlotJuggler. With Lab 6 present, the existing plotter also works from the repo root.

```bash
d="$HOME/eskf_lab_results/demo"
python3 submission/lab6_EKF_filter/plot_errors.py "$d/encimu_cv.csv" "$d/odom.csv" --out "$d"
```

The original plotter uses generic EKF labels. Identify the actual ESKF configuration in figure captions.

## What ran

The three inputs are wheel encoders, IMU (yaw rate and forward acceleration), and both. The `_cv` cases ignore commands. The `_cmd` cases also use the recorded velocity command for prediction. Stock `/odom` is a separate baseline. Neither it nor `/tb3/ground_truth/odom` enters a filter. The reference uses stationary IMU samples before the start marker and scores from start through end at 50 Hz in a common starting frame.

The reference demo should produce 1,358 samples and seven rows. The nominal fused case without commands has position RMSE 0.013642 m and heading RMSE 0.068871 degrees. The nine bags include physical slip settings recorded in Gazebo. This replay excludes the additional synthetic noise sweeps and live trajectory collection. Replaying a bag again does not add a trial.