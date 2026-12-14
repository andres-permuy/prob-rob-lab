"""
AI USAGE DISCLAIMER + ADAPTED FROM LAB 4, ASSIGNMENT 9!!!

As described in our project proposal, we wanted to automate the experiment to ensure that each sensor configuration was evaluated
consistently using identical prerecorded trajectories.

Codex assisted with the ROS 2 bag reader, data collection, output paths, and CSV export.  It was also used to make sure our output were
saved in the correct folders in our repo.

The report plots are generated separately in report.py.

The rosbag reading implementation was also adapted from our work in Lab 4, Assignment 9.

The ESKF implementation, motion models, measurement models, replay sequencing, and error calculations are contained in eskf.py.
"""

import argparse
import csv
from pathlib import Path

import numpy as np
import rosbag2_py
import yaml
from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String

from lab4_odom.ekf_error import yaw_from_quaternion
from . import eskf

# Only the first four streams enter the estimator.
TOPICS = {
    '/trajectory/status': ('status', String),
    '/cmd_vel': ('command', TwistStamped),
    '/imu': ('imu', Imu),
    '/joint_states': ('joints', JointState),
    '/odom': ('odom', Odometry),
    '/tb3/ground_truth/odom': ('truth', Odometry),
}


def read_bag(bag):
    """Read one MCAP using the Lab 4 Assignment 9 reader pattern.

    Args:
        bag: ROS 2 recording directory.
    Returns:
        Estimator events and separate comparison poses.
    """
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))
    events = []
    poses = {'truth': [], 'odom': []}

    # Use simulation stamps, independent of recorder arrival order.
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        key, msg_type = TOPICS[topic]
        msg = deserialize_message(raw, msg_type)
        if key in poses:
            pose = msg.pose.pose
            poses[key].append((eskf.timestamp(msg.header.stamp) / eskf.NS,
                               pose.position.x, pose.position.y,
                               yaw_from_quaternion(pose.orientation)))
        else:
            events.append(eskf.decode(key, msg))
    return events, poses


def run(bag, settings, out):
    """Export one drive with the selected project backend.

    Args:
        bag: ROS 2 recording directory.
        settings: Installed project YAML as a dictionary.
        out: Destination for this drive's CSVs.
    """
    events, poses = read_bag(bag)
    ticks = []
    estimates = {key: [] for key in settings['configs']}

    def collect(stamp, snapshots):
        """Store a common output sample.
        Args: stamp is in nanoseconds and snapshots holds each filter state.
        """
        ticks.append(stamp / eskf.NS)
        for key, state in snapshots.items():
            estimates[key].append((*state.x[:3], *np.sqrt(state.P.diagonal()[:3])))

    # A new dispatcher resets the filters at every recording.
    eskf.Dispatcher(settings, collect).replay(events)
    t = np.asarray(ticks)
    tables, summary = eskf.compare(t, estimates, poses, settings['max_gap_s'])

    # CSV names and units
    out.mkdir(parents=True, exist_ok=True)
    for key, table in tables.items():
        np.savetxt(out / f'{key}.csv', table, delimiter=',', comments='',
                   header='t,ex,ey,epos,etheta,sx,sy,sth,x,y,theta,gx,gy,gtheta')

    with (out / 'summary.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['config', 'n_samples', 'ate_rmse_m', 'heading_rmse_deg', 'final_err_m'])
        writer.writerows(summary)
    print(f'\n{bag.name}   {len(t)} samples    {out / "summary.csv"}')
    print(f'{"Config":<14}{"RMSE [m]":>12}{"RMSE [deg]":>14}{"Final [m]":>12}')
    for key, _, pos, yaw, final in summary:
        print(f'{key:<14}{pos:12.6f}{yaw:14.6f}{final:12.6f}')

def submission_directory(share):
    package = (share / 'package.xml').resolve().parent
    if (package / 'src/final_project/experiment.py').is_file():
        return package.parent / 'submission/final_project'
    for parent in share.parents:
        if (parent / '.colcon_install_layout').is_file():
            matches = list((parent.parent / 'src').glob('*/prob_rob_labs/src/final_project/experiment.py'))
            if len(matches) == 1:
                return matches[0].parents[3] / 'submission/final_project'
            break
    raise SystemExit('Cannot locate a unique lab checkout. Use ros2 run prob_rob_labs final_project --out DIR.')

def main():
    """Run one bag or all immediate bag folders in a collection."""
    parser = argparse.ArgumentParser(description=__doc__)
    share = get_package_share_path('prob_rob_labs')
    parser.add_argument('bag', type=Path, nargs='?', default=share / 'reference_ros_bag',
                        help='One recording or a collection. Defaults to all bundled drives.')
    parser.add_argument('--out', type=Path, help='Write only per-drive CSVs to this directory.')
    args = parser.parse_args()
    root = args.bag.expanduser().resolve()
    bags = [root] if (root / 'metadata.yaml').is_file() else sorted(
        path.parent for path in root.glob('*/metadata.yaml'))
    if not bags:
        parser.error(f'No ROS 2 recordings found in {root}')

    # Read the copy installed by the existing lab package.
    config = share / 'config' / 'final_project.yaml'
    settings = yaml.safe_load(config.read_text())

    # Keep explicit exports independent of the submission and its plots.
    if args.out is not None:
        output = args.out.expanduser().resolve()
    else:
        submission = submission_directory(share)
        output = submission / 'data/runs'

    # Only a full bundled replay refreshes the shared report files.
    full_report = args.out is None and root == (share / 'reference_ros_bag').resolve()
    if full_report:
        from . import report
        if {bag.name for bag in bags} != set(report.DRIVES):
            parser.error('The bundled drive list is incomplete or changed. Rebuild the lab package or use --out.')

    for bag in bags:
        run(bag, settings, output / bag.name)

    if full_report:
        report.export(output, submission)
