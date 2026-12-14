"""Planar error-state Kalman filter for TurtleBot3."""

import math
import numpy as np


# ==============================================
# Error-State Kalman Filter
# ==============================================

class ESKF:
    """Estimate the planar motion of the TurtleBot3."""

    def __init__(self, x0, Cov_err, max_dt):
        """Initialize the nominal state and error covariance.

        Args:
            x0: Initial nominal state.
            Cov_err: Initial error-state covariance.
        """

        # State [x, y, theta, v, omega, a, b_g, b_a].
        self.x = np.array(x0, dtype=float)

        # Covariance is error since ESKF not EKF
        self.Cov_err = np.array(Cov_err, dtype=float, copy=True)

        # We need dt for max prediction substep [s].
        self.max_dt = max_dt

    # ==============================================
    # Prediction
    # ==============================================

    def predict(self, dt):
        px, py, theta, v, omega = self.x[:5]

        # Find heading halfway through the step
        theta_mid = theta + 0.5 * omega * dt

        # State Entries
        self.x[0] = px + v * dt * math.cos(theta_mid)
        self.x[1] = py + v * dt * math.sin(theta_mid)
        self.x[2] = math.remainder(theta + omega * dt, 2 * math.pi)
        self.x[3] = v + self.x[5] * dt

    # ==============================================
    # Correction
    # ==============================================

    def correct(self, z, z_pred, H, R):
    
            # Subtract the predicted measurement from the actual measurement.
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