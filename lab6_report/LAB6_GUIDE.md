# Lab 6 – EKF Localization (Filter): Fast-Track Guide

## 0. Things you MUST verify (I couldn't see your workspace)
| Item | Check with | Where to fix |
|---|---|---|
| Corner message type | `ros2 topic info /vision_cyan/corners` | `import` at top of `ekf_localization.py` |
| Ground-truth topic/type | `ros2 topic list \| grep -i ground` + `ros2 topic info <topic>` | `ekf_error.py` (param `ground_truth_topic`, `PoseStamped` import) |
| Landmark x,y | open the world `.sdf` in the class repo, read each cylinder `<pose>` | `config/landmarks.yaml` |
| Spawn pose of robot | world/launch file | `initial_pose` param |
| Camera offset | `ros2 run tf2_ros tf2_echo base_link camera_rgb_frame` (node reads it automatically) | – |
| Your Lab 5 variance model | your Assignment 4 | `sigma_d_rel`, `sigma_d_min`, `sigma_theta` params |

## 1. Environment (Windows)
PowerShell: `wsl` (or open your Linux/Distrobox terminal), then `distrobox enter <name>`.
Everything below runs INSIDE Linux. Edit files from Windows via `\\wsl$\<distro>\home\<you>\...` or VS Code "WSL" extension.

## 2. Install the files
Copy into your existing `prob_rob_labs` package:
```
config/landmarks.yaml        -> prob_rob_labs/config/
launch/ekf_launch.py         -> prob_rob_labs/launch/
prob_rob_labs/*.py           -> prob_rob_labs/prob_rob_labs/   (the python module dir)
```
`setup.py` additions:
```python
entry_points={'console_scripts': [
    # ...your existing ones...
    'ekf_localization = prob_rob_labs.ekf_localization:main',
    'ekf_error        = prob_rob_labs.ekf_error:main',
    'map_odom_tf      = prob_rob_labs.map_odom_tf:main',
]},
# data_files (add if missing):
(os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
(os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
```
(needs `import os; from glob import glob` at top.) Add `<depend>tf2_ros</depend>` and `python3-yaml` in `package.xml` if missing.
Build: `cd ~/ros2_ws && colcon build --packages-select prob_rob_labs --symlink-install && source install/setup.bash`

## 3. Run
Terminal 1: `ros2 launch prob_rob_labs turtlebot3_among_landmarks_launch.py`
Terminal 2: `ros2 launch prob_rob_labs ekf_launch.py`   (starts world→map static TF, EKF, error node, map→odom TF)
Terminal 3: teleop / joystick.  Terminal 4: `rviz2` (Fixed Frame = `map`, add TF, Pose/Odometry, camera image).

## 4. How each assignment is handled
- **A1 (map + node skeleton)** – `landmarks.yaml` = dict color→{x,y,height,radius}; node takes `map_file` parameter (`--ros-args -p map_file:=...` or launch arg `map_file:=...`). Dict gives O(1) retrieval by color.
- **A2 (all landmarks, no duplicated code)** – loop over map keys, build topic `/vision_<color>/corners`, `partial(self.corners_cb, color)`. One callback.
- **A3 (EKF node)** – `ekf_localization.py`: data-driven timing (state time, first measurement sacrificed, negative dt dropped, last velocity reused, |w|<eps linear branch, base_link↔camera_rgb_frame handled via TF offset + chained Jacobian). Publishes `/ekf_pose` (PoseWithCovarianceStamped, `map` frame).
- **A4 (error node)** – `ekf_error.py` publishes `/ekf_error/{x,y,position,theta}` and `/ekf_error/sigma_*`. Plot: `ros2 run rqt_plot rqt_plot /ekf_error/position/data /ekf_error/theta/data`. Optional CSV: `csv_path:=err.csv`.
  *Required demo*: drive AWAY from landmarks (error grows), then turn toward one (error drops). To contrast with odometry-only, run once with `enable_updates:=false` (dead reckoning) and once with `true`; overlay both plots in the report. Record with Win+G (Xbox Game Bar), OBS, or `ros2`-side screen recorder.
- **A5 (map→odom TF)** – `map_odom_tf.py`: on each `/ekf_pose_corrected` (published only after a measurement update) compute `T_map_odom = T_map_base · T_odom_base⁻¹`; a 30 Hz timer re-broadcasts it. Screenshot: `ros2 run rqt_tf_tree rqt_tf_tree` (expect world→map→odom→base_link→camera…). RViz video with Fixed Frame `world`/`map`, TF display on.

## 5. Tuning / troubleshooting
- Filter diverges / jumps: bearing sign wrong → check Lab 5 sign (θ positive = landmark to the LEFT). Verify with the sanity test: robot facing landmark → bearing≈0, innovation small.
- Distance innovation large at all times: wrong landmark coordinates or wrong initial pose.
- Over-confident (error outside 3σ): raise `alphas` and/or `sigma_*`. Under-confident / sluggish correction: lower them.
- `use_sim_time` must be true everywhere (launch does it). rqt_plot: `ros2 run rqt_plot rqt_plot --ros-args -p use_sim_time:=true` if needed.
- No `/camera/camera_info` data: QoS mismatch → try `ros2 topic info -v` and set sensor-data QoS.
- "waiting for TF base_link->camera_rgb_frame": launch the simulation first / check robot_state_publisher.
- Quick sanity test: `ros2 topic echo /ekf_pose --once`, `ros2 topic hz /ekf_pose_corrected` (only >0 when a landmark is in view).

## 6. Report
`report/lab6_report.tex` – compile with `pdflatex lab6_report.tex` (or Overleaf). Put screenshots in `report/figs/` with the file names used in the .tex, and code in `report/code/`.
