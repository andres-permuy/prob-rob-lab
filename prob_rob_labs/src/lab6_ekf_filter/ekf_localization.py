#!/usr/bin/env python3
"""Lab 6 - EKF localization with known correspondences (Probabilistic Robotics, Table 7.2).

State: mu = [x, y, theta] of base_link in the map frame.
Prediction : arc / velocity motion model driven by /odom twist.
Measurement: [distance, bearing] to a colored landmark from the camera (Lab 5 pipeline),
             measured in camera_rgb_frame, fused through the base_link->camera offset.
"""
import math
from functools import partial

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener

from prob_rob_msgs.msg import Point2DArrayStamped
from lab5_vision.landmark_measurement import landmark_pixel_geometry   # your Lab 5 Assignment 1
from lab5_vision.landmark_measurement_variance import landmark_measurement_variance   # your Lab 5 Assignment 4


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quat(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class EKFLocalization(Node):
    def __init__(self):
        super().__init__('ekf_localization')
        P = self.declare_parameter
        P('map_file', '')
        P('odom_topic', '/odom')
        P('camera_info_topic', '/camera/camera_info')
        P('corners_topic_template', '/vision_{color}/corners')
        P('pose_topic', '/ekf_pose')
        P('corrected_pose_topic', '/ekf_pose_corrected')   # only published after a measurement update
        P('map_frame', 'map')
        P('base_frame', 'base_link')
        P('camera_frame', 'camera_rgb_frame')
        P('alphas', [0.1, 0.01, 0.01, 0.1])                # motion noise a1..a4 (tune!)
        P('eps', 1e-4)                                     # |w| below this -> linear motion
        P('initial_pose', [-1.5, 0.0, 0.0])                # spawn pose in map (x, y, theta): -x -1.5 -y 0.0 in launch
        P('initial_std', [0.05, 0.05, 0.05])
        dyn = ParameterDescriptor(dynamic_typing=True)
        P('q_scale_d', 1.0, dyn)                           # multiplies the Lab 5 distance variance
        P('q_scale_theta', 1.0, dyn)                       # multiplies the Lab 5 bearing variance
        P('distance_offset', 0.0, dyn)                     # [m] added to measured distance (bias correction)
        P('gate_chi2', 0.0, dyn)                           # Mahalanobis gate on innovation (0 = off); e.g. 25-100
        P('init_offset_x', 0.0, dyn)                       # deliberate initial pose error [m] (for the demo)
        P('init_offset_y', 0.0, dyn)
        P('init_offset_yaw', 0.0, dyn)                     # [rad]
        P('init_std_xy', 0.0, dyn)                         # >0 overrides initial_std for x, y [m]
        P('init_std_theta', 0.0, dyn)                      # >0 overrides initial_std for theta [rad]
        P('log_innovation', False)                         # print innovations to diagnose bias
        P('edge_margin', 5.0)                              # px; same as Lab 5 edge_margin_px
        P('min_points', 2)
        P('enable_updates', True)                          # False -> pure dead reckoning (for the demo)

        gp = lambda n: self.get_parameter(n).value
        self.alphas = gp('alphas'); self.eps = gp('eps')
        self.qs_d = float(gp('q_scale_d')); self.qs_th = float(gp('q_scale_theta'))
        self.d_off = float(gp('distance_offset')); self.gate = float(gp('gate_chi2')); self.log_innov = gp('log_innovation')
        self.margin = gp('edge_margin'); self.min_pts = gp('min_points')
        self.enable_updates = gp('enable_updates')
        self.map_frame = gp('map_frame')
        self.base_frame = gp('base_frame'); self.cam_frame = gp('camera_frame')

        # ---- map: color -> landmark dict (O(1) retrieval by color) ----
        with open(gp('map_file'), 'r') as f:
            self.landmarks = yaml.safe_load(f)['landmarks']
        self.get_logger().info(f'Loaded {len(self.landmarks)} landmarks: {list(self.landmarks)}')

        # ---- state ----
        self.mu = np.array(gp('initial_pose'), dtype=float) + np.array(
            [float(gp('init_offset_x')), float(gp('init_offset_y')), float(gp('init_offset_yaw'))])
        std = [float(v) for v in gp('initial_std')]
        if float(gp('init_std_xy')) > 0.0:
            std[0] = std[1] = float(gp('init_std_xy'))
        if float(gp('init_std_theta')) > 0.0:
            std[2] = float(gp('init_std_theta'))
        self.Sigma = np.diag(np.square(std))
        self.t = None                    # time associated with the state
        self.initialized = False
        self.v = 0.0; self.w = 0.0       # last known velocity
        self.cam = None                  # camera intrinsics
        self.cam_off = None              # (ox, oy, oyaw) of camera in base_link

        self.tf_buffer = Buffer(); self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, gp('pose_topic'), 10)
        self.corr_pub = self.create_publisher(PoseWithCovarianceStamped, gp('corrected_pose_topic'), 10)
        self.create_subscription(Odometry, gp('odom_topic'), self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, gp('camera_info_topic'), self.info_cb, qos_profile_sensor_data)

        # one subscription per map color; color captured with partial -> a single shared callback
        self.corner_subs = []
        for color in self.landmarks:
            topic = gp('corners_topic_template').format(color=color)
            self.corner_subs.append(self.create_subscription(
                Point2DArrayStamped, topic, partial(self.corners_cb, color), qos_profile_sensor_data))

    # ------------------------------------------------------------------ callbacks
    def info_cb(self, msg):
        if self.cam is None:
            self.cam = dict(fx=msg.p[0], cx=msg.p[2], fy=msg.p[5], cy=msg.p[6],
                            w=msg.width, h=msg.height)

    def odom_cb(self, msg):

        if not self.initialized:
            self.v = msg.twist.twist.linear.x
            self.w = msg.twist.twist.angular.z
            return

        t = stamp_to_sec(msg.header.stamp)
        dt = t - self.t

        if dt < 0:
            return

        if dt > 0:
            self.predict(dt)
            self.t = t

        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

        self.publish(self.pose_pub)

    def corners_cb(self, color, msg):
        if self.cam is None:
            return
        z = self.measure(color, msg)
        if z is None:
            return                      # landmark partially visible / bad -> drop
        t = stamp_to_sec(msg.header.stamp)
        if not self.initialized:        # first measurement is "sacrificed" to set the time reference
            self.t = t; self.initialized = True
            self.get_logger().info('EKF initialised')
            return
        dt = t - self.t
        if dt < 0:
            return
        if dt > 0:
            self.predict(dt)
            self.t = t
        if self.enable_updates and self.update_camera_offset() and self.update(color, *z):
            self.publish(self.corr_pub)
        self.publish(self.pose_pub)

    # ------------------------------------------------------------------ vision (Lab 5)
    def measure(self, color, msg):
        """Same algorithm as lab5_vision/landmark_distance_bearing.py. Returns (d, bearing) or None."""
        if len(msg.points) < self.min_pts:
            return None
        points = np.array([[p.x, p.y] for p in msg.points])
        geometry = landmark_pixel_geometry(points)
        if geometry is None:
            return None
        delta_y_p, x_p = geometry
        c = self.cam
        x_min, y_min = points.min(axis=0)
        x_max, y_max = points.max(axis=0)
        m = self.margin
        if (x_min <= m or x_max >= c['w'] - 1 - m or y_min <= m or y_max >= c['h'] - 1 - m):
            return None                 # clipped by the field of view -> skewed axis, drop
        h = self.landmarks[color]['height']
        shape_ratio = (delta_y_p / c['fy']) / ((x_max - x_min) / c['fx'])
        expected = h / (2.0 * self.landmarks[color].get('radius', 0.1))
        if not 0.75 * expected <= shape_ratio <= 1.5 * expected:
            return None                 # thin strip / partial side view
        bearing = math.atan((c['cx'] - x_p) / c['fx'])      # left-positive
        dist = h * c['fy'] / (delta_y_p * math.cos(bearing))
        dist += self.d_off
        if not math.isfinite(dist) or dist <= 0.0:
            return None
        return dist, bearing

    def update_camera_offset(self):
        if self.cam_off is not None:
            return True
        try:
            tr = self.tf_buffer.lookup_transform(self.base_frame, self.cam_frame, Time())
        except Exception as e:
            self.get_logger().warn(f'waiting for TF {self.base_frame}->{self.cam_frame}: {e}',
                                   throttle_duration_sec=2.0)
            return False
        t = tr.transform
        self.cam_off = (t.translation.x, t.translation.y, yaw_from_quat(t.rotation))
        self.get_logger().info(f'camera offset in base_link: {self.cam_off}')
        return True

    # ------------------------------------------------------------------ EKF prediction
    def predict(self, dt):
        x, y, th = self.mu
        v, w = self.v, self.w
        a1, a2, a3, a4 = self.alphas
        G = np.eye(3)
        if abs(w) < self.eps:                                   # straight-line motion
            self.mu = np.array([x + v * math.cos(th) * dt, y + v * math.sin(th) * dt, th])
            G[0, 2] = -v * math.sin(th) * dt
            G[1, 2] = v * math.cos(th) * dt
            V = np.array([
                [math.cos(th) * dt,
                -0.5 * v * math.sin(th) * dt**2],

                [math.sin(th) * dt,
                0.5 * v * math.cos(th) * dt**2],

                [0.0, dt]
            ])
        else:                                                   # arc motion
            thn = th + w * dt
            r = v / w
            self.mu = np.array([x - r * math.sin(th) + r * math.sin(thn),
                                y + r * math.cos(th) - r * math.cos(thn),
                                thn])
            G[0, 2] = -r * math.cos(th) + r * math.cos(thn)
            G[1, 2] = -r * math.sin(th) + r * math.sin(thn)
            V = np.array([
                [(-math.sin(th) + math.sin(thn)) / w,
                 v * (math.sin(th) - math.sin(thn)) / w**2 + v * math.cos(thn) * dt / w],
                [(math.cos(th) - math.cos(thn)) / w,
                 -v * (math.cos(th) - math.cos(thn)) / w**2 + v * math.sin(thn) * dt / w],
                [0.0, dt]])
        M = np.diag([a1 * v * v + a2 * w * w, a3 * v * v + a4 * w * w])
        self.Sigma = G @ self.Sigma @ G.T + V @ M @ V.T
        self.mu[2] = wrap(self.mu[2])

    # ------------------------------------------------------------------ EKF innovation
    def update(self, color, d_meas, th_meas):
        lm = self.landmarks[color]
        ox, oy, oyaw = self.cam_off
        x, y, th = self.mu
        c, s = math.cos(th), math.sin(th)
        # 1) transform predicted base pose -> camera-lens pose
        cx = x + ox * c - oy * s
        cy = y + ox * s + oy * c
        cth = th + oyaw
        dx, dy = lm['x'] - cx, lm['y'] - cy
        q = dx * dx + dy * dy
        sq = math.sqrt(q)
        if sq < 1e-3:
            return False
        z_hat = np.array([sq, wrap(math.atan2(dy, dx) - cth)])
        # 2) Jacobian wrt camera pose, chained to base pose (equivalent to transforming back)
        Hc = np.array([[-dx / sq, -dy / sq, 0.0],
                       [dy / q, -dx / q, -1.0]])
        J = np.array([[1.0, 0.0, -ox * s - oy * c],
                      [0.0, 1.0, ox * c - oy * s],
                      [0.0, 0.0, 1.0]])
        H = Hc @ J
        var_d, var_th = landmark_measurement_variance(d_meas)      # Lab 5 empirical model
        Q = np.diag([self.qs_d * var_d, self.qs_th * var_th])
        S = H @ self.Sigma @ H.T + Q
        nu = np.array([d_meas - z_hat[0], wrap(th_meas - z_hat[1])])
        maha = float(nu @ np.linalg.solve(S, nu))              # squared Mahalanobis distance of the innovation
        if self.gate > 0.0 and maha > self.gate:
            self.get_logger().warn(f'{color}: outlier rejected (maha={maha:.1f}, nu_d={nu[0]:+.2f}, nu_th={nu[1]:+.3f})',
                                   throttle_duration_sec=1.0)
            return False
        K = self.Sigma @ H.T @ np.linalg.inv(S)
        if self.log_innov:
            self.get_logger().info(
                f'{color}: d={d_meas:.2f} zhat={z_hat[0]:.2f} nu_d={nu[0]:+.3f} nu_th={nu[1]:+.4f} maha={maha:.1f}',
                throttle_duration_sec=0.5)
        self.mu = self.mu + K @ nu
        self.mu[2] = wrap(self.mu[2])
        I_KH = np.eye(3) - K @ H
        self.Sigma = I_KH @ self.Sigma @ I_KH.T + K @ Q @ K.T      # Joseph form (stays PSD)
        return True

    # ------------------------------------------------------------------ output
    def publish(self, pub):
        m = PoseWithCovarianceStamped()
        m.header.stamp = Time(seconds=self.t).to_msg()
        m.header.frame_id = self.map_frame
        m.pose.pose.position.x = float(self.mu[0])
        m.pose.pose.position.y = float(self.mu[1])
        m.pose.pose.orientation.z = math.sin(self.mu[2] / 2)
        m.pose.pose.orientation.w = math.cos(self.mu[2] / 2)
        cov = [0.0] * 36
        idx = [0, 1, 5]                                        # x, y, yaw in the 6x6 layout
        for i in range(3):
            for j in range(3):
                cov[idx[i] * 6 + idx[j]] = float(self.Sigma[i, j])
        m.pose.covariance = cov
        pub.publish(m)


def main():
    rclpy.init()
    node = EKFLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
