"""Planar error-state Kalman filter for TurtleBot3."""

import math
import numpy as np


# ==============================================
# Error-State Kalman Filter
# ==============================================

class ESKF:
    """Estimate the planar motion of the TurtleBot3."""

    def __init__(self, x0, Cov_err, max_dt, process_var_per_sec=None):
        """Initialize the nominal state and error covariance.

        Args:
            x0: Initial eight-element nominal state.
            Cov_err: Initial 8 x 8 error-state covariance.
            max_dt: Maximum prediction substep in seconds.
            process_var_per_sec: Eight process variance rates, in state order, per second.
        """

        # State [x, y, theta, v, omega, a, b_g, b_a].
        self.x = np.array(x0, dtype=float)

        # Covariance is error since ESKF not EKF
        self.Cov_err = np.array(Cov_err, dtype=float, copy=True)

        # We need dt for max prediction substep [s].
        self.max_dt = max_dt

        # Store one process variance rate per state in the same state order as x.
        if process_var_per_sec is None:
            process_var_per_sec = np.zeros(8)
        self.process_var_per_sec = np.array(process_var_per_sec, dtype=float, copy=True)

    # ==============================================
    # Prediction
    # ==============================================


    def predict(self, dt):
        """Advance the filter over an elapsed time interval.

        Args:
            dt: Total elapsed time in seconds.
        """
        # Measurements with the same timestamp need no prediction between them.
        if dt <= 0.0:
            return

        # Split the interval into equal steps no longer than max_dt.
        num_steps = math.ceil(dt / self.max_dt)
        step_dt = dt / num_steps

        for _ in range(num_steps):
            self._predict_step(step_dt)

    def _predict_step(self, dt):
        """Advance the nominal state and error covariance by one motion step.

        Adapted from Lab 4.

        Args:
            dt: Duration of this prediction step in seconds.
        """
        px, py, theta, v, omega = self.x[:5]

        # Find heading halfway through the step
        theta_mid = theta + 0.5 * omega * dt

        # State Entries
        self.x[0] = px + v * dt * math.cos(theta_mid)
        self.x[1] = py + v * dt * math.sin(theta_mid)
        self.x[2] = math.remainder(theta + omega * dt, 2 * math.pi)
        self.x[3] = v + self.x[5] * dt

        # F Jacobian

        # Linearize the motion step in state order [x, y, theta, v, omega, a, b_g, b_a].
        F = np.eye(8)

        # Position sensitivity to heading, forward speed, and yaw rate.
        F[0, 2] = -v * dt * math.sin(theta_mid)
        F[0, 3] = dt * math.cos(theta_mid)
        F[0, 4] = F[0, 2] * (dt / 2.0)

        F[1, 2] = v * dt * math.cos(theta_mid)
        F[1, 3] = dt * math.sin(theta_mid)
        F[1, 4] = F[1, 2] * (dt / 2.0)

        # Yaw rate advances heading, and acceleration advances forward speed.
        F[2, 4] = dt
        F[3, 5] = dt

        # Propagate the prior covariance and add process noise
        Q_d = np.diag(self.process_var_per_sec * dt)
        self.Cov_err = F @ self.Cov_err @ F.T + Q_d

    # ==============================================
    # Correction
    # ==============================================

    def correct(self, z, z_pred, H, R):
        """Apply a measurement correction to the nominal state and error covariance.

        Adapted from Lab 4.

        Args:
            z: Measured values as a one-dimensional array.
            z_pred: Predicted values in the same order as z.
            H: Measurement Jacobian evaluated at the predicted state.
            R: Measurement noise covariance.
        """
    
        # Subtract predicted measurement from actual measurement.
        innovation = z - z_pred

        # Combine predicted measurement uncertainty with sensor noise.
        S = H @ self.Cov_err @ H.T + R

        # Compute how much the innovation should change the state.
        K = self.Cov_err @ H.T @ np.linalg.inv(S)
        #print(innovation[0], S[0, 0], K[3, 0])

        # Applying correction
        delta_x = K @ innovation
        self.x = self.x + delta_x

        # Wrap the corrected heading into [-pi, pi].
        self.x[2] = math.remainder(self.x[2], 2 * math.pi)

        # Update Covarience
        self.Cov_err = (np.eye(8) - K @ H) @ self.Cov_err
        self.Cov_err = (self.Cov_err + self.Cov_err.T) / 2.0

    # ==============================================
    # Measurement Models
    # ==============================================

    # This section is where I setup the different sensors

    # Wheel encoders
    def update_encoders(self, z, wheel_radius, wheel_separation, R):
        """Correct the state using right and left wheel encoder rates.

        Adapted from Lab 4.

        Args:
            z: Right and left wheel rates in [rad/s].
            wheel_radius: Wheel radius in [m].
            wheel_separation: Distance between the wheels in [m].
            R: 2 x 2 wheel measurement covariance.
        """
        half_track = wheel_separation / 2.0

        # Adapting the two wheel rows from Lab 4 to the eight-state filter.
        H = np.array([
            [0, 0, 0, 1 / wheel_radius,  half_track / wheel_radius, 0, 0, 0],
            [0, 0, 0, 1 / wheel_radius, -half_track / wheel_radius, 0, 0, 0],
        ])

        # Predict the wheel rates and apply the shared correction.
        z_pred = H @ self.x
        self.correct(z, z_pred, H, R)


    # IMU
    def update_imu(self, z, R, imu_lever_arm_x=0.0):
        """Correct the state using the gyro and forward accelerometer.

        Args:
            z: Yaw rate in [rad/s], then forward acceleration in [m/s^2.
            R: 2 x 2 measurement covariance in the same order as z.
            imu_lever_arm_x: Forward offset of the IMU in metres.
        """
        omega, a, b_g, b_a = self.x[4:8]

        # Predict both sensor readings, including their estimated biases.
        z_pred = np.array([omega + b_g, a + b_a - imu_lever_arm_x * omega**2])

        # Differentiate the two predicted readings in state order.
        H = np.array([
            [0, 0, 0, 0, 1,                            0, 1, 0],
            [0, 0, 0, 0, -2 * imu_lever_arm_x * omega, 1, 0, 1],
        ])

        self.correct(z, z_pred, H, R)