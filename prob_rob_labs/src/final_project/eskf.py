"""
AI DISCLAIMER FOR THIS SCRIPT!!!

Our experiment was designed around the ESKF concepts presented in lecture and the comparison of multiple sensor configurations.  After using 
the lectures to implement a base ESKF and designing the experiment, AI was used to clean-up several errors related to data processing,
calculations, execution, and validation.  The biggest uses were in:

- ROS 2 data handling
- Syntax sanity checks and debugging
- Experimental Automation / Automatic testing like was done with the prewritten trajectories disclosed in previous labs.

In the docstings of the comments, in addition to the usual discriptions we typically provide of what it is, the args, and the returns, we've included
a note if we took that function from a previous lab and adapted it, or if the function was suggested by AI to improve the script overall.  

Any AI suggested funcitons either grately simplified the other functions that call it, or are used solely for ROS2 specific data handling and 
processing that falls outside of the scope of the actual experiment.


The command response model, command covariance, and wheel encoder, measurement equations were adapted from our Lab 4 EKF odometry scripts.

If there are any issues please let us know!  app2164@columbia.edu
"""


import json
import math

import numpy as np

# State order: position, heading, forward speed, yaw rate, acceleration and biases.
PX, PY, TH, V, W, A, BG, BA = range(8)
N = 8
NS = 1_000_000_000
STOPPED = (0.0, 0.0)
WHEEL_JOINTS = ("wheel_right_joint", "wheel_left_joint")
IMU_CHANNELS = ("gyro", "accel")


# ==============================================
# Main Error State Kalman Filter
# ==============================================

# This version of using an ESKF is less complex than the 3D examples in class since we're using a planar robot.
# As we wrote in the proposal, we're using it for learning and the sake of using it, not because it's better than EKF for this.

def symmetrize(P):
    """
    AI-ASSISTED UTILITY!!!

    Remove roundoff asymmetry.
    Args: P is a covariance matrix.
    Returns: The symmetric part of P.
    """
    return 0.5 * (P + P.T)


class ESKF:
    """Track the nominal state x and the covariance P of local error."""

    def __init__(self, x0, P0, max_dt):
        """Initialize filter.
        Args: x0 and P0 are the initial state and covariance. max_dt is in seconds.
        """
        # Sampling must never change the filter's working arrays.
        self.x = np.array(x0, dtype=float)
        self.P = symmetrize(np.asarray(P0, dtype=float))
        self.max_dt = max_dt

    def predict(self, model, u, dt):
        """Advance the state and error covariance.
        Args: model supplies the motion step, u the command and dt elapsed seconds.
        """
        # Several sensors can arrive at the same instant.
        if dt <= 0.0:
            return
        n = max(1, math.ceil(dt / self.max_dt - 1e-9))
        h = dt / n

        # Linearize each substep at its own starting state.
        for _ in range(n):
            self.x, F, Qd = model.step(self.x, u, h)
            self.P = F @ self.P @ F.T + Qd
        self.P = symmetrize(self.P)

    def update(self, z, expected, H, R):
        """Correct the estimate using one wheel or IMU observation.
        Args: z and expected are the observed and predicted measurements.
              H is the measurement Jacobian and R the measurement covariance.
        """
        # Solve for the gain without explicitly inverting the innovation covariance.
        nu = z - expected
        P = self.P
        PHt = P @ H.T
        S = symmetrize(H @ PHt + R)
        K = np.linalg.solve(S, PHt.T).T
        dx = K @ nu

        # Use the Joseph form to update the covariance.
        I_KH = np.eye(N) - K @ H
        self.P = symmetrize(I_KH @ P @ I_KH.T + K @ R @ K.T)

        # Inject the error. The planar reset Jacobian is the identity.
        self.x = self.x + dx
        self.x[TH] = math.remainder(self.x[TH], 2.0 * math.pi)


# ==============================================
# Motion models
# ==============================================


class MotionModel:
    """Share the planar kinematics and process noise between both predictors."""

    def __init__(self, common, process):
        """
        ADAPTED FROM LAB 4!!!

        Load process parameters once per configuration.
        Args: common holds shared YAML settings and process selects cv or cmd.
        """
        p = common["process"][process]
        noise = common["noise"]
        self.uses_command = process == "cmd"

        # Motion noise is variance per second. Bias walks are given as standard deviations.
        self.qc = np.array([0, 0, 0, p.get("q_v", 0), p.get("q_omega", 0), p.get("q_a", 0),
                            float(noise["bg_random_walk"]) ** 2,
                            float(noise["ba_random_walk"]) ** 2], dtype=float)

        if self.uses_command:
            self.G_v, self.G_w = p["G_v"], p["G_w"]
            self.tau_v, self.tau_w = float(p["tau_v_track"]), float(p["tau_w"])
            self.a_max = p.get("a_max")
            self.timeout = p.get("cmd_timeout", 1.0)
            self.Sigma_u = np.diag(np.square(p["sigma_u"], dtype=float))

    def step(self, x, u, dt):
        """
        ADAPTED FROM LAB 4!!!

        Propagate one substep and linearize the motion.
        Args: x is the state, u the velocity command and dt the step in seconds.
        Returns: Predicted state, transition Jacobian and process covariance.
        """
        # Integrate the pose at the midpoint heading for both predictors.
        xn = x.copy()
        F = np.eye(N)
        th, v, w = x[TH], x[V], x[W]
        thm = th + 0.5 * w * dt
        c, s = math.cos(thm), math.sin(thm)
        xn[PX] = x[PX] + v * dt * c
        xn[PY] = x[PY] + v * dt * s
        xn[TH] = math.remainder(th + w * dt, 2.0 * math.pi)

        # Position derivatives with respect to heading, speed and yaw rate.
        F[PX, TH], F[PY, TH] = -v * dt * s, v * dt * c
        F[PX, V], F[PY, V] = dt * c, dt * s
        F[PX, W], F[PY, W] = -0.5 * v * dt * dt * s, 0.5 * v * dt * dt * c
        F[TH, W] = dt
        Qd = np.diag(self.qc * dt)

        # With no command, propagate speed using the current acceleration.
        if not self.uses_command:
            xn[V] = x[V] + x[A] * dt
            F[V, A] = dt
            return xn, F, Qd

        # The commanded model also propagates input uncertainty through Lu.
        u_v, u_w = u
        Lu = np.zeros((N, 2))
        alpha_v = 0.1 ** (dt / self.tau_v)
        d = (1.0 - alpha_v) * (self.G_v * u_v - x[V])
        lim = math.inf if self.a_max is None else self.a_max * dt
        F[A, A] = 0.0
        if abs(d) < lim:
            F[V, V] = alpha_v
            F[A, V] = -(1.0 - alpha_v) / dt
            Lu[V, 0] = self.G_v * (1.0 - alpha_v)
            Lu[A, 0] = self.G_v * (1.0 - alpha_v) / dt
        else:
            # Saturation fixes the acceleration for this step.
            d = math.copysign(lim, d)
        xn[V] = x[V] + d
        xn[A] = d / dt

        # Apply the Lab 4 angular lag.
        alpha_w = 0.1 ** (dt / self.tau_w)
        xn[W] = alpha_w * x[W] + self.G_w * (1.0 - alpha_w) * u_w
        F[W, W] = alpha_w
        Lu[W, 1] = self.G_w * (1.0 - alpha_w)

        return xn, F, Lu @ self.Sigma_u @ Lu.T + Qd


# ==============================================
# Sensor configuration, calibration and updates
# ==============================================


class EskfRunner:
    """Run a single sensor combination using its own state and clock."""

    def __init__(self, common, spec):
        """
        ADAPTED FROM LAB 4
         
        Prepare the measurements enabled for one filter.
        Args: common holds the shared YAML settings and spec selects sensors and motion.
        """
        self.model = MotionModel(common, spec["process"])
        self.init = common["init"]
        self.sensors = spec["sensors"]
        robot, noise, timing = common["robot"], common["noise"], common["timing"]

        # A null rate accepts every reading on that channel.
        self.max_dt = float(timing["max_dt"])
        if self.max_dt <= 0 or not math.isfinite(self.max_dt):
            raise ValueError("max_dt must be positive")
        enc_hz, imu_hz = timing.get("enc_rate_hz"), timing.get("imu_rate_hz")
        self.enc_period = 1.0 / enc_hz if enc_hz else 0.0
        self.imu_period = 1.0 / imu_hz if imu_hz else 0.0
        self.last_enc = self.last_imu = -math.inf

        # The wheel Jacobian is constant for the entire drive.
        if "encoders" in self.sensors:
            self.radius = float(robot["wheel_radius"])
            self.half = float(robot["wheel_separation"]) / 2.0
            self.H_enc = np.zeros((2, N))
            self.H_enc[:, V] = 1.0 / self.radius
            self.H_enc[:, W] = (self.half / self.radius, -self.half / self.radius)
            std = math.hypot(float(noise["enc_std"]), float(noise["enc_std_extra"]))
            self.R_enc = np.eye(2) * std ** 2

        # Use gyro then accelerometer for the readings and covariance rows.
        self.imu_rows = [i for i, key in enumerate(IMU_CHANNELS) if key in self.sensors]
        self.lever = float(robot.get("imu_lever_arm_x", 0.0))
        scale = float(noise["imu_noise_scale"])
        stds = [math.hypot(scale * float(noise[key + "_std_gz"]), float(noise[key + "_std_extra"]))
                for key in IMU_CHANNELS if key in self.sensors]
        self.R_imu = np.diag(np.square(stds))
        self.H_imu = np.zeros((2, N))
        self.H_imu[0, W] = self.H_imu[0, BG] = 1.0
        self.H_imu[1, A] = self.H_imu[1, BA] = 1.0

        # Set the clock only after calibration.
        self.u = STOPPED
        self.expiry = -math.inf
        self.t = None
        self.parked_imu = []

    def start(self, t):
        """Initialize the filter from the parked calibration window.
        Args: t is the start time in simulation seconds.
        """
        init = self.init
        x = np.zeros(N)
        x[:3] = init["pose"]

        # Square the initial standard deviations in state order.
        std = [*init["std_pose"], init["std_v"], init["std_omega"], init["std_a"],
               init["std_bg"], init["std_ba"]]
        P = np.diag(np.square(std, dtype=float))

        # Only use readings strictly before the start marker.
        end = round(t * NS)
        begin = end - round(init.get("calibration_window_s", 2.0) * NS)
        biases = {"gyro": (BG, "std_bg_calibrated"), "accel": (BA, "std_ba_calibrated")}
        for channel in self.imu_rows:
            key = IMU_CHANNELS[channel]
            if not init[key + "_bias_calibration"]:
                continue
            samples = [z[channel] for stamp, z in self.parked_imu if begin <= stamp < end]
            if len(samples) < init["min_samples"]:
                raise ValueError(f"Insufficient parked {key} readings")
            index, std_key = biases[key]
            x[index] = np.mean(samples)
            P[index, index] = float(init[std_key]) ** 2

        self.parked_imu.clear()
        self.filter = ESKF(x, P, self.max_dt)
        self.t = t

    def advance(self, t, *, snapshot=False):
        """Predict to a sensor timestamp or sample an independent copy.
        Args: t is in seconds. Set snapshot to leave the running filter unchanged.
        Returns: The predicted filter at t.
        """
        state = self.filter
        if snapshot:
            state = ESKF(state.x, state.P, self.max_dt)

        # Split a step if the last command expires partway through it.
        begin = self.t
        if begin < self.expiry < t:
            state.predict(self.model, self.u, self.expiry - begin)
            begin = self.expiry
        command = self.u if begin < self.expiry else STOPPED
        state.predict(self.model, command, t - begin)
        if not snapshot:
            self.t = t
        return state

    def on_command(self, t, values):
        """Switch commands after predicting with the previous input.
        Args: t is in seconds. The values tuple holds forward speed and yaw rate.
        """
        # Ignore commands entirely for the command-independent model.
        if not self.model.uses_command:
            return
        if self.t is not None:
            self.advance(t)
        self.u = values
        self.expiry = t + self.model.timeout

    def on_imu(self, t, values):
        """Collect parked readings or correct the state from the IMU.
        Args: t is in seconds. The values tuple holds yaw rate and forward acceleration.
        """
        if not self.imu_rows:
            return
        if self.t is None:
            self.parked_imu.append((round(t * NS), values))
            return
        if t - self.last_imu < self.imu_period - 1e-9:
            return
        self.last_imu = t
        state = self.advance(t)
        x = state.x

        # Include the bias of each sensor and the forward offset of the IMU.
        expected = np.array([x[W] + x[BG], x[A] + x[BA] - self.lever * x[W] ** 2])
        self.H_imu[1, W] = -2.0 * self.lever * x[W]

        # Apply all enabled IMU channels in one update.
        rows = self.imu_rows
        state.update(np.asarray(values)[rows], expected[rows], self.H_imu[rows], self.R_imu)

    def on_joints(self, t, values):
        """
        ADAPTED FROM LAB 4!!!
        
        Correct the state with the right and left wheel speeds.
        Args: t is in seconds. The values tuple holds both angular speeds in rad/s.
        """
        if self.t is None or "encoders" not in self.sensors:
            return
        if t - self.last_enc < self.enc_period - 1e-9:
            return
        self.last_enc = t
        state = self.advance(t)

        # Positive yaw increases the right wheel speed.
        turn = self.half * state.x[W]
        v = state.x[V]
        expected = np.array([v + turn, v - turn]) / self.radius
        state.update(values, expected, self.H_enc, self.R_enc)


# ==============================================
# ROS 2 Message Processing
# ==============================================

# IMPORTANT!!!
# This section is primarily AI-assisted ROS 2 utilities for timestamp conversion, message extraction and sensor data validation.


def timestamp(stamp):
    """
    AI-ASSISTED UTILITY!!!

    Convert a ROS timestamp to integer nanoseconds.
    Args: stamp contains the ROS seconds and nanoseconds.
    Returns: Time in nanoseconds.
    """
    return stamp.sec * NS + stamp.nanosec


def decode(source, message):
    """
    AI-ASSISTED DATA PROCESSING!!!

    We were having trouble getting different data from different sources and had codex come up with a fucntion that made it easier, then added comments.
    So this function is for ROS message extraction and validation, and extracts only the channels the estimator may use.
    Args: source names the input and message is the decoded ROS message.
    Returns: Timestamp in nanoseconds, event kind and values.
    """
    # Status messages store the simulation time in JSON.
    if source == "status":
        marker = json.loads(message.data)
        return round(marker["t"] * NS), marker["event"], ()

    stamp = timestamp(message.header.stamp)
    if source == "command":
        values = message.twist.linear.x, message.twist.angular.z
    elif source == "imu":
        values = message.angular_velocity.z, message.linear_acceleration.x
    elif source == "joints":
        # Resolve names each time because JointState has no fixed array order.
        names = message.name
        if len(names) != len(message.velocity) or any(names.count(k) != 1 for k in WHEEL_JOINTS):
            raise ValueError("Invalid joint names or wheel velocities")
        values = tuple(message.velocity[names.index(k)] for k in WHEEL_JOINTS)
    else:
        raise ValueError(f"forbidden estimator input {source}")
    if not all(map(math.isfinite, values)):
        raise ValueError(f"nonfinite {source}")
    return stamp, source, values

# ==============================================
# Experiment Automation and Replay
# ==============================================
# IMPORTANT!!!
# 
# This section has an AI-assisted implementation of the experimental sequencing and synchronized filter evaluation.  Added docstrings so it's not a blackbox.


class Dispatcher:
    def __init__(self, settings, output):
        """Set the shared sampling clock and create independent filters.
        Args: settings is the project YAML. The output callback receives snapshots.
        """
        self.output = output
        self.period = round(NS / settings["score_hz"])
        if self.period <= 0:
            raise ValueError("Invalid score rate")
        self.runners = {name: EskfRunner(settings["common"], spec)
                        for name, spec in settings["configs"].items()}

    def replay(self, events):
        """Run the sensors and scoring clock in timestamp order.
        Args: events is the list of decoded markers and measurements.
        """
        markers = [(kind, t) for t, kind, _ in events if kind in ("ready", "start", "end")]
        times = dict(markers)
        if len(markers) != 3 or len(times) != 3:
            raise ValueError("Expected one ready, start and end marker")
        ready, start, end = times["ready"], times["start"], times["end"]
        if not ready <= start < end:
            raise ValueError("Out-of-order trajectory markers")
        handlers = {"command": EskfRunner.on_command, "imu": EskfRunner.on_imu,
                    "joints": EskfRunner.on_joints}
        schedule = [(t, kind, z) for t, kind, z in events
                    if ready <= t <= end and kind in handlers]
        if {kind for _, kind, _ in schedule} != handlers.keys():
            raise ValueError("Missing command, IMU or wheel data")
        schedule.append((start, "start", ()))
        schedule.extend((t, "sample", ()) for t in range(start, end, self.period))
        schedule.append((end, "sample", ()))
        order = ("start", "command", "imu", "joints", "sample")
        schedule.sort(key=lambda row: (row[0], order.index(row[1])))
        previous = None
        for stamp, kind, values in schedule:
            if previous == (stamp, kind):
                raise ValueError(f"Duplicate {kind} at {stamp}")
            previous = stamp, kind
            t = stamp / NS
            if kind == "start":
                for runner in self.runners.values():
                    runner.start(t)
            elif kind == "sample":
                states = {key: runner.advance(t, snapshot=True)
                          for key, runner in self.runners.items()}
                self.output(stamp, states)
            else:
                if kind == "command" and stamp < start and any(values):
                    raise ValueError("Nonzero command during calibration")
                for runner in self.runners.values():
                    handlers[kind](runner, t, values)


# ==============================================
# Ground truth, odometry and error metrics
# ==============================================


def wrap(angle):
    """
    AI-ASSISTED UTILITY!!!
    
    Wrap heading errors across the angle discontinuity.
    Args: angle is a scalar or array in radians.
    Returns: Angles in [-pi, pi).
    """
    return (np.asarray(angle, dtype=float) + np.pi) % (2.0 * np.pi) - np.pi


def interp_pose(query, t, x, y, theta):
    """
    AI-ASSISTED DATA PROCESSING!!!
    
    Interpolate planar poses on the scoring clock.
    Args: query and t give requested and recorded seconds. x, y and theta give poses.
    Returns: Interpolated positions in metres and headings in radians.
    """
    # Unwrap before interpolation so a turn through pi takes the short path.
    return (np.interp(query, t, x), np.interp(query, t, y),
            wrap(np.interp(query, t, np.unwrap(theta))))


def compare(t, estimates, poses, max_gap):
    """Compare each pose history with ground truth in the drive's starting frame.
    Args: t gives the score times. The estimates include poses and standard deviations.
          The poses hold truth and odometry. max_gap limits interpolation in seconds.
    Returns: Lab 6 trace columns and one summary row per configuration.
    """
    # Align odometry and truth separately to the drive start.
    references = {}
    for name, rows in poses.items():
        if len(rows) < 2:
            raise ValueError(f"Missing {name} pose history")
        stamps, x, y, theta = np.asarray(sorted(rows)).T
        window = (stamps[1:] >= t[0]) & (stamps[:-1] <= t[-1])
        if (stamps[0] > t[0] or stamps[-1] < t[-1]
                or np.any(np.diff(stamps)[window] > max_gap)):
            raise ValueError(f"Incomplete {name} coverage")

        # Translate and rotate the recorded poses into their starting frame.
        x0, y0, yaw0 = interp_pose(t[0], stamps, x, y, theta)
        c, s = np.cos(yaw0), np.sin(yaw0)
        dx, dy = x - x0, y - y0
        local = (c * dx + s * dy, -s * dx + c * dy, wrap(theta - yaw0))
        references[name] = np.column_stack(interp_pose(t, stamps, *local))

    # Stock odometry has no ESKF uncertainty estimate.
    truth = references["truth"]
    estimates["odom"] = np.column_stack((references["odom"], np.full_like(truth, np.nan)))
    tables, summary = {}, []
    for name, samples in estimates.items():
        samples = np.asarray(samples)
        pose, sigma = samples[:, :3], samples[:, 3:]
        if not np.isfinite(pose).all():
            raise ValueError(f"Nonfinite estimate for {name}")

        # Keep signed traces in radians and report heading RMSE in degrees.
        ex, ey, eth = (pose - truth).T
        eth = wrap(eth)
        pos2 = ex**2 + ey**2
        dist = np.sqrt(pos2)
        tables[name] = np.column_stack((t, ex, ey, dist, eth, sigma, pose, truth))
        summary.append((name, len(t), np.sqrt(pos2.mean()),
                        np.degrees(np.sqrt((eth**2).mean())), dist[-1]))
    return tables, summary
