#!/usr/bin/env python3
"""Lab 6 Assignment 5 - publish map->odom at 30 Hz.

T_map_odom = T_map_base (EKF, measurement-corrected) * inverse(T_odom_base (from TF)).
The stored transform changes ONLY when /ekf_pose_corrected arrives (a measurement was fused).
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def mat(x, y, th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1.0]])


class MapOdomTF(Node):
    def __init__(self):
        super().__init__('map_odom_tf')
        self.declare_parameter('corrected_pose_topic', '/ekf_pose_corrected')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.map_f = self.get_parameter('map_frame').value
        self.odom_f = self.get_parameter('odom_frame').value
        self.base_f = self.get_parameter('base_frame').value
        self.buf = Buffer(); self.lis = TransformListener(self.buf, self)
        self.br = TransformBroadcaster(self)
        self.T = None                                   # (x, y, yaw) of odom in map
        self.create_subscription(PoseWithCovarianceStamped,
                                 self.get_parameter('corrected_pose_topic').value, self.cb, 10)
        self.create_timer(1.0 / 30.0, self.tick)

    def cb(self, msg):
        try:
            tr = self.buf.lookup_transform(self.odom_f, self.base_f, Time.from_msg(msg.header.stamp))
        except Exception:
            try:
                tr = self.buf.lookup_transform(self.odom_f, self.base_f, Time())   # latest as fallback
            except Exception as e:
                self.get_logger().warn(f'no odom->base_link yet: {e}', throttle_duration_sec=2.0)
                return
        p = msg.pose.pose
        T_map_base = mat(p.position.x, p.position.y, yaw(p.orientation))
        T_odom_base = mat(tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation))
        Tm = T_map_base @ np.linalg.inv(T_odom_base)
        self.T = (Tm[0, 2], Tm[1, 2], math.atan2(Tm[1, 0], Tm[0, 0]))

    def tick(self):
        if self.T is None:
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.map_f
        t.child_frame_id = self.odom_f
        t.transform.translation.x = float(self.T[0])
        t.transform.translation.y = float(self.T[1])
        t.transform.rotation.z = math.sin(self.T[2] / 2)
        t.transform.rotation.w = math.cos(self.T[2] / 2)
        self.br.sendTransform(t)


def main():
    rclpy.init()
    n = MapOdomTF()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
