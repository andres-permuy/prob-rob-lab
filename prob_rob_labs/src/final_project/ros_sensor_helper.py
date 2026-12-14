"""
Read ROS 2 bags and extract the messages needed by the replay.

Bag reading follows Lab 4 Assignment 9. Yaw conversion comes from Lab 4.
Timestamp conversion.

This is code of secondary interest as it's mainly specific ROS data handling outside of the 
scope of the experiment learning goal.  As a result, this was primarily made and tested with
AI (both Claude and Codex) to get everything working well.
"""

import json
import math

import rosbag2_py
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

from lab4_odom.ekf_error import yaw_from_quaternion

NS = 1_000_000_000
WHEEL_JOINTS = ('wheel_right_joint', 'wheel_left_joint')

# Map each bag topic to its replay name and ROS message type.
# Odometry and truth are used only for scoring.
TOPICS = {
    '/trajectory/status': ('status', String),
    '/cmd_vel': ('command', TwistStamped),
    '/imu': ('imu', Imu),
    '/joint_states': ('joints', JointState),
    '/odom': ('odom', Odometry),
    '/tb3/ground_truth/odom': ('truth', Odometry),
}
POSE_TOPICS = ('odom', 'truth')


def timestamp(stamp):
    """(int) Convert a ROS timestamp to nanoseconds."""
    return stamp.sec * NS + stamp.nanosec


def decode(source, message):
    """(tuple) Convert a ROS message to a replay event."""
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


def pose_row(msg):
    """(tuple) Turn an Odometry msg into a (t,x,y,yaw) row."""
    pose = msg.pose.pose
    t = timestamp(msg.header.stamp) / NS
    return t, pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation)


def read_bag(bag):
    """(tuple) Read one recorded drive into filter inputs and comparison poses."""
    # same reader setup as Lab 4 assignment 9 (analyze_eval_run.py)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))

    # Read only topics used by the filters or scoring.
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))

    events = []
    poses = {name: [] for name in POSE_TOPICS}
    while reader.has_next():
        # the third value is the recorder's receive time; timing comes from header stamps.
        topic, raw, _ = reader.read_next()
        name, msg_type = TOPICS[topic]
        msg = deserialize_message(raw, msg_type)
        if name in poses:
            poses[name].append(pose_row(msg))
        else:
            events.append(decode(name, msg))
    return events, poses
