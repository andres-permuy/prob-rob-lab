"""Replay filter configurations and score their pose estimates.

AI Disclaimer:

This script is split into two parts, primary architechtural design that is within scope of our project, and secondary code that is 
using specific ros applications to run automated sequences whose syntax and execution is beyond the learning scope of the project and
experiment.  

AI (both ChatGPT & Claude) were used for the SECONDARY CODE SECTION to get the primary design working and connected to the
rest of the experiment.  For PRIMARY code, AI was used as a discussion peer and guide for help to determine what needed to be written since
this kind of script is beyond normal testing.
"""

import math
from copy import deepcopy

import numpy as np

from .eskf_and_data import ESKF

NS = 1_000_000_000
STATE_SIZE = 8
BG, BA = 6, 7
STOPPED = (0.0, 0.0)
IMU_CHANNELS = ('gyro', 'accel')


# =======================================================================
# Primary study code - filter setup, calibration, and sensor timing
# =======================================================================

class EskfRunner:
    """Keep one configuration, filter state, and prediction clock together."""

    def __init__(self, common, spec):
        """Store the filter settings and measurement noise for one configuration.

        Args:
            common: Shared robot, initialization, noise, and timing settings.
            spec: Predictor and enabled sensors for this configuration.
        """
        process = common['process'][spec['process']]
        self.command_model = process if spec['process'] == 'cmd' else None
        self.init = common['init']
        self.sensors = spec['sensors']
        robot, noise, timing = common['robot'], common['noise'], common['timing']

        # Motion settings are variance rates. Square the bias walk standard deviations.
        self.process_rates = np.array([
            0, 0, 0, process.get('q_v', 0), process.get('q_omega', 0), process.get('q_a', 0),
            float(noise['bg_random_walk']) ** 2, float(noise['ba_random_walk']) ** 2,
        ], dtype=float)

        self.max_dt = float(timing['max_dt'])
        # Secondary support checks that the configured substep size is valid.
        if self.max_dt <= 0 or not math.isfinite(self.max_dt):
            raise ValueError('max_dt must be positive')

        # The configured rates decide which samples reach the filter.
        # A null rate accepts every reading on that channel.
        enc_hz, imu_hz = timing.get('enc_rate_hz'), timing.get('imu_rate_hz')
        self.enc_period = 1.0 / enc_hz if enc_hz else 0.0
        self.imu_period = 1.0 / imu_hz if imu_hz else 0.0
        self.last_enc = self.last_imu = -math.inf

        # Load wheel geometry and rate measurement noise from the experiment settings.
        if 'encoders' in self.sensors:
            self.radius = float(robot['wheel_radius'])
            self.wheel_separation = float(robot['wheel_separation'])
            std = math.hypot(float(noise['enc_std']), float(noise['enc_std_extra']))
            self.R_enc = np.eye(2) * std ** 2

        # Keep the measurement covariance in gyro, accelerometer order.
        self.imu_rows = [i for i, key in enumerate(IMU_CHANNELS) if key in self.sensors]
        self.lever = float(robot.get('imu_lever_arm_x', 0.0))
        scale = float(noise['imu_noise_scale'])
        stds = [
            math.hypot(scale * float(noise[key + '_std_gz']), float(noise[key + '_std_extra']))
            for key in IMU_CHANNELS if key in self.sensors
        ]
        self.R_imu = np.diag(np.square(stds))

        print(f"Filter initialized | Sensors: {self.sensors}")
        print(f"Process noise rates: {self.process_rates}")
        print(f"Encoder period: {self.enc_period:.4f}s | IMU period: {self.imu_period:.4f}s")
        print(f"IMU measurement covariance:\n{self.R_imu}")
        # Set the clock only after calibration.
        self.u = STOPPED
        self.expiry = -math.inf
        self.t = None
        self.parked_imu = []


    def start(self, t):
        """Initialize the filter using IMU readings from before the start marker.

        Args:
            t: Start time in simulation seconds.
        """
        init = self.init
        x = np.zeros(STATE_SIZE)
        x[:3] = init['pose']

        # Square the initial standard deviations in state order.
        std = [*init['std_pose'], init['std_v'], init['std_omega'], init['std_a'],
               init['std_bg'], init['std_ba']]
        P = np.diag(np.square(std, dtype=float))


        # Only use readings strictly before the start marker.
        # We use the start time as the upper boundary of the calibration window.
        end = round(t * NS)

        # Calculate the beginning of the calibration window.
        begin = end - round(init.get('calibration_window_s', 2.0) * NS)

        print(f"\nStarting calibration at {t:.3f}s")
        print(f"Calibration window: {begin / NS:.3f}s to {end / NS:.3f}s")
        print(f"Parked IMU readings available: {len(self.parked_imu)}")

        parked_readings = []
        for (stamp, readings) in self.parked_imu:
            if begin <= stamp < end:
                parked_readings.append(readings)

        # Map each IMU channel to:
        # 1. Its corresponding position in the ESKF state vector.
        # 2. The configuration key containing its calibrated standard deviation.                
        biases = {'gyro': (BG, 'std_bg_calibrated'), 'accel': (BA, 'std_ba_calibrated')}

        # Iterate through the IMU channels enabled for this filter configuration.
        for channel in self.imu_rows:
            key = IMU_CHANNELS[channel]
            if not init[key + '_bias_calibration']:
                continue
            # The resulting samples contain only measurements from the configured stationary calibration window.
            samples = [reading[channel] for reading in parked_readings]
            print(f"{key} calibration: {len(samples)} samples collected")

            if len(samples) < init['min_samples']:
                raise ValueError(f"Insufficient parked {key} readings")
            index, std_key = biases[key]
            x[index] = np.mean(samples)

            # Update the corresponding diagonal entry of the initial covariance matrix using the calibrated standard deviation.
            P[index, index] = float(init[std_key]) ** 2
            
            print(f"{key} bias: {x[index]:.8f} | Calibrated variance: {P[index, index]:.8f}")
        
        self.parked_imu.clear()
        self.filter = ESKF(x, P, self.max_dt, process_var_per_sec=self.process_rates, command_model=self.command_model)
        self.t = t
        #print(f"Initial pose: {self.filter.x[:3]}")
        #print(f"Initial gyro bias: {self.filter.x[BG]:.8f}")
        #print(f"Initial accel bias: {self.filter.x[BA]:.8f}")

    def advance(self, t, *, snapshot=False):
        """(ESKF) Predict to a sensor update or scoring time.

        Args:
            t: Target time in simulation seconds.
            snapshot: Predict an independent copy for scoring.
        Returns:
            Filter at the target time.
        """
        # Scoring must leave the running estimate unchanged.
        # Secondary support uses a copy to isolate the scoring prediction.
        state = deepcopy(self.filter) if snapshot else self.filter

        # The study chooses when each command stops influencing prediction.
        # Split a step if the last command expires partway through it.
        begin = self.t

        # Split prediction if the current command expires during this interval.
        if self.command_model is not None:
            if begin < self.expiry < t:
                state.predict(self.expiry - begin, command=self.u)
                begin = self.expiry

            # Stop the robot once the command expires.
            command = self.u if begin < self.expiry else STOPPED
            state.predict(t - begin, command=command)
        else:
            state.predict(t - begin)
        if not snapshot:
            self.t = t


        #print(f"Prediction: {self.t:.3f}s -> {t:.3f}s | Snapshot: {snapshot}")
        #print(f"Predicted pose: {state.x[:3]}")

        return state

    def on_command(self, t, values):
        """Predict with the previous command, then store the new one.

        Args:
            t: Command time in simulation seconds.
            values: Forward speed and yaw rate.
        """
        # Ignore commands entirely for the command-independent model.
        if self.command_model is None:
            return

        # Apply the previous command up to the arrival of the new command.
        if self.t is not None:
            self.advance(t)
        self.u = values
        self.expiry = t + self.command_model.get('cmd_timeout', 1.0)
        #print(f"Command received at {t:.3f}s: speed={values[0]:.3f}, yaw_rate={values[1]:.3f}")
        #print(f"Command expires at {self.expiry:.3f}s")

    def on_imu(self, t, values):
        """Collect parked samples or update the filter with the enabled IMU channels.

        Args:
            t: Measurement time in simulation seconds.
            values: Yaw rate and forward acceleration.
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
        state.update_imu(values, self.R_imu, self.lever, rows=self.imu_rows)
        #print(f"IMU update at {t:.3f}s | Gyro: {values[0]:.6f} | Accel: {values[1]:.6f}")
        #print(f"Updated pose: {state.x[:3]}")

    def on_joints(self, t, values):
        """Update the filter with the right and left wheel rates.

        The wheel measurement model is in eskf_and_data.py and follows Lab 4.

        Args:
            t: Measurement time in simulation seconds.
            values: Right and left wheel rates in rad/s.
        """
        if self.t is None or 'encoders' not in self.sensors:
            return
        if t - self.last_enc < self.enc_period - 1e-9:
            return
        self.last_enc = t
        state = self.advance(t)

        state.update_encoders(np.asarray(values), self.radius, self.wheel_separation, self.R_enc)

        #print(f"Wheel update at {t:.3f}s | Right: {values[0]:.4f} | Left: {values[1]:.4f}")
        #print(f"Updated pose: {state.x[:3]}")


# ========================================================
# Primary study code - event order and scoring times
# ========================================================


class Dispatcher:
    """Replay the same measurements and scoring clock across all configurations."""

    def __init__(self, settings, output):
        """Create the configuration runners and set the scoring period.

        Args:
            settings: Contents of config/final_project.yaml.
            output: Callback that receives the timestamp and scoring snapshots.
        """
        self.output = output
        self.period = round(NS / settings['score_hz'])
        if self.period <= 0:
            raise ValueError('Invalid score rate')
        self.runners = {
            name: EskfRunner(settings['common'], spec)
            for name, spec in settings['configs'].items()
        }

    def replay(self, events):
        """Replay events in timestamp order and collect a common set of scoring samples.

        Args:
            events: Decoded (stamp_ns, kind, values) tuples from one drive.
        """
        markers = [(kind, t) for t, kind, _ in events if kind in ('ready', 'start', 'end')]
        times = dict(markers)
        # Secondary support checks the trajectory markers before scheduling events.
        if len(markers) != 3 or len(times) != 3:
            raise ValueError('Expected one ready, start and end marker')
        ready, start, end = times['ready'], times['start'], times['end']
        if not ready <= start < end:
            raise ValueError('Out-of-order trajectory markers')
        handlers = {
            'command': EskfRunner.on_command,
            'imu': EskfRunner.on_imu,
            'joints': EskfRunner.on_joints,
        }
        schedule = [(t, kind, z) for t, kind, z in events
                    if ready <= t <= end and kind in handlers]
        # Secondary support checks that the bag contains every input stream.
        if {kind for _, kind, _ in schedule} != handlers.keys():
            raise ValueError('Missing command, IMU or wheel data')
        schedule.append((start, 'start', ()))
        schedule.extend((t, 'sample', ()) for t in range(start, end, self.period))
        # Include the exact end time even if it falls between scoring ticks.
        schedule.append((end, 'sample', ()))
        # Start first, then apply sensor updates before scoring at the same time.
        order = ('start', 'command', 'imu', 'joints', 'sample')
        schedule.sort(key=lambda row: (row[0], order.index(row[1])))
        previous = None
        for stamp, kind, values in schedule:
            if previous == (stamp, kind):
                raise ValueError(f"Duplicate {kind} at {stamp}")
            previous = stamp, kind
            t = stamp / NS
            if kind == 'start':
                for runner in self.runners.values():
                    runner.start(t)
            elif kind == 'sample':
                states = {key: runner.advance(t, snapshot=True)
                          for key, runner in self.runners.items()}
                self.output(stamp, states)
                #print(f"Scoring at {t:.3f}s")
            else:
                if kind == 'command' and stamp < start and any(values):
                    raise ValueError('Nonzero command during calibration')
                for runner in self.runners.values():
                    handlers[kind](runner, t, values)

        print(f"Replaying {len(schedule)} scheduled events")
        print(f"Trajectory: {ready / NS:.3f}s -> {end / NS:.3f}s")
        print(f"Scoring period: {self.period / NS:.4f}s")


# ==============================================================
# Secondary support - angle wrapping and pose interpolation
# ==============================================================


def wrap(angle):
    """Wrap a heading or heading error into [-pi, pi)."""
    return (np.asarray(angle, dtype=float) + np.pi) % (2.0 * np.pi) - np.pi


def interp_pose(query, t, x, y, theta):
    """(tuple) Interpolate recorded poses at the scoring times."""
    return (np.interp(query, t, x), np.interp(query, t, y),
            wrap(np.interp(query, t, np.unwrap(theta))))


# ==============================================
# Primary study code - frame alignment, baseline, and error metrics
# ==============================================


def compare(t, estimates, poses, max_gap):
    """(tuple) Compare all estimated poses with ground truth in the drive's starting frame.

    Args:
        t: Scoring times in seconds.
        estimates: Pose and standard deviation rows for each filter.
        poses: Recorded truth and odometry pose histories.
        max_gap: Maximum allowed interval between recorded poses.
    Returns:
        Trace tables and one error summary row per configuration.
    """
    # Align odometry and truth separately to the drive start.
    references = {}
    for name, rows in poses.items():

        # Coverage?
        if len(rows) < 2:
            raise ValueError(f"Missing {name} pose history")
        stamps, x, y, theta = np.asarray(sorted(rows)).T
        window = (stamps[1:] >= t[0]) & (stamps[:-1] <= t[-1])

        # Find the starting pose at t[0]
        if (stamps[0] > t[0] or stamps[-1] < t[-1] or np.any(np.diff(stamps)[window] > max_gap)):
            raise ValueError(f"Incomplete {name} coverage")

        # Translate and rotate the recorded poses into their starting frame.
        x0, y0, yaw0 = interp_pose(t[0], stamps, x, y, theta)

        # Translate the recorded positions
        dx, dy = x - x0, y - y0

        # Rotate by -yaw0
        c, s = np.cos(yaw0), np.sin(yaw0)

        # Sample the local poses
        local = (c * dx + s * dy, -s * dx + c * dy, wrap(theta - yaw0))
        references[name] = np.column_stack(interp_pose(t, stamps, *local))

    # Stock odometry has no ESKF uncertainty estimate.
    truth = references['truth']
    estimates['odom'] = np.column_stack((references['odom'], np.full_like(truth, np.nan)))
    tables, summary = {}, []
    for name, samples in estimates.items():
        samples = np.asarray(samples)
        pose, sigma = samples[:, :3], samples[:, 3:]
        if not np.isfinite(pose).all():
            raise ValueError(f"Nonfinite estimate for {name}")

        # Keep signed traces in radians and report heading RMSE in degrees.
        ex, ey, eth = (pose - truth).T

        # Heading Error processing (wrapped RMSE in [deg])
        eth = wrap(eth)
        heading_rmse_deg = np.degrees(np.sqrt((eth**2).mean()))

        # Distance at each sample
        dist = np.hypot(ex, ey)
        position_rmse = np.sqrt(((dist)**2).mean())
        final_position_error = dist[-1]
        tables[name] = np.column_stack((t, ex, ey, dist, eth, sigma, pose, truth))
        summary.append((name, len(t), position_rmse, heading_rmse_deg, final_position_error))

    print(f"{name}: Position RMSE={position_rmse:.4f}m | "
          f"Heading RMSE={heading_rmse_deg:.4f}deg | "
          f"Final error={final_position_error:.4f}m")
    
    
    
    return tables, summary


# ==========================================================
# Secondary support - collect and return scoring samples
# ==========================================================

def run_filters(events, settings):
    """(tuple) Replay one drive's events through every selected filter configuration."""
    ticks = []
    estimates = {name: [] for name in settings['configs']}

    def collect(stamp, states):
        """Store one scoring sample from every filter."""
        ticks.append(stamp / NS)
        for name, state in states.items():
            # Pose standard deviations come from the first three diagonal entries.
            sigma = np.sqrt(np.diag(state.Cov_err)[:3])
            estimates[name].append((*state.x[:3], *sigma))

    # Dispatch one stream of events and collect every configuration at each scoring tick.
    Dispatcher(settings, collect).replay(events)
    return np.asarray(ticks), estimates

