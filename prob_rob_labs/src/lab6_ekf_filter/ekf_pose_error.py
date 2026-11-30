#!/usr/bin/env python3
"""Lab 6 Assignment 4 - compare /ekf_pose with ground truth, publish errors (+ optional CSV)."""
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class EKFError(Node):
    def __init__(self):
        super().__init__('ekf_pose_error')
        self.declare_parameter('ground_truth_topic', '/tb3/ground_truth/pose')
        self.declare_parameter('ekf_topic', '/ekf_pose')
        self.declare_parameter('csv_path', '')
        self.gt = None
        self.create_subscription(PoseStamped, self.get_parameter('ground_truth_topic').value, self.gt_cb, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, self.get_parameter('ekf_topic').value, self.ekf_cb, 10)
        names = ['x', 'y', 'position', 'theta', 'sigma_x', 'sigma_y', 'sigma_theta']
        self.pubs = {n: self.create_publisher(Float64, f'/ekf_error/{n}', 10) for n in names}
        path = self.get_parameter('csv_path').value
        self.csv = open(path, 'w') if (isinstance(path, str) and path.lower() not in ('', 'off', 'none', 'disabled', 'false')) else None
        if self.csv:
            self.csv.write('t,ex,ey,epos,etheta,sx,sy,sth\n')

    def gt_cb(self, msg):
        self.gt = msg.pose

    def ekf_cb(self, msg):
        if self.gt is None:
            return
        p, g = msg.pose.pose, self.gt
        ex = p.position.x - g.position.x
        ey = p.position.y - g.position.y
        eth = wrap(yaw(p.orientation) - yaw(g.orientation))
        c = msg.pose.covariance
        vals = dict(x=ex, y=ey, position=math.hypot(ex, ey), theta=eth,
                    sigma_x=math.sqrt(max(c[0], 0.0)), sigma_y=math.sqrt(max(c[7], 0.0)),
                    sigma_theta=math.sqrt(max(c[35], 0.0)))
        for k, v in vals.items():
            self.pubs[k].publish(Float64(data=float(v)))
        if self.csv:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.csv.write(f"{t},{ex},{ey},{vals['position']},{eth},"
                           f"{vals['sigma_x']},{vals['sigma_y']},{vals['sigma_theta']}\n")
            self.csv.flush()


def main():
    rclpy.init()
    n = EKFError()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
