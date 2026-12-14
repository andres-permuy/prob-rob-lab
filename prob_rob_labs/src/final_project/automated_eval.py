"""Handwritten offline replay of the bundled final-project rosbags.

AI disclosure: Claude was used as a discussion peer to explain the structure and the
ROS 2 APIs. The program logic is handwritten.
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
from . import eskf, report

# Bag topic -> (str) name eskf expects, (type) message type
# the first four feed the filters. odom and truth are only used for scoring.
TOPICS = {
    '/trajectory/status': ('status', String),
    '/cmd_vel': ('command', TwistStamped),
    '/imu': ('imu', Imu),
    '/joint_states': ('joints', JointState),
    '/odom': ('odom', Odometry),
    '/tb3/ground_truth/odom': ('truth', Odometry),
}
POSE_TOPICS = ('odom', 'truth')

# column names for the per-config trace CSVs. from Lab 6 plotter and PlotJuggler.
TRACE_COLUMNS = 't,ex,ey,epos,etheta,sx,sy,sth,x,y,theta,gx,gy,gtheta'
SUMMARY_COLUMNS = ['config', 'n_samples', 'ate_rmse_m', 'heading_rmse_deg', 'final_err_m']


def find_bags(root):
    """(list) Return root if it is a bag folder, else the bag folders directly inside it."""
    if (root / 'metadata.yaml').is_file():
        return [root]
    return sorted(meta.parent for meta in root.glob('*/metadata.yaml'))


def find_submission(share):
    """(Path) Find this checkout's submission/final_project folder from the installed package.

    Args:
        share: pathlib.Path of the installed prob_rob_labs share folder.
    Returns:
        The submission/final_project folder of the source checkout.
    """
    # a --symlink-install build links package.xml back to the source checkout.
    package = (share / 'package.xml').resolve().parent
    if (package / 'src/final_project/automated_eval.py').is_file():
        return package.parent / 'submission/final_project'

    # a copied install: look for exactly one checkout under the workspace's src/ folder.
    for parent in share.parents:
        if (parent / '.colcon_install_layout').is_file():
            found = list((parent.parent / 'src').glob(
                '*/prob_rob_labs/src/final_project/automated_eval.py'))
            if len(found) == 1:
                return found[0].parents[3] / 'submission/final_project'
            break
    raise SystemExit('cannot find a unique lab checkout; use --out DIR instead')


def run_filters(events, settings):
    """(tuple) Replay one drive's events thru every filter configs.

    Args:
        events: (stamp_ns, kind, values) tuples from read_bag.
        settings: Contents of config/final_project.yaml.
    Returns:
        t: Score times in seconds, 50 Hz from the start marker to the end marker.
        estimates: {config: rows of (x, y, theta, sigma_x, sigma_y, sigma_theta)}.
    """
    ticks = []
    estimates = {name: [] for name in settings['configs']}

    def collect(stamp, states):
        """Store one scoring sample from every filter.

        Args:
            stamp: Sample time in nanoseconds.
            states: {config: filter}, each with state vector x and covariance P.
        """
        ticks.append(stamp / eskf.NS)
        for name, state in states.items():
            # x[:3] is x, y, theta. Their std are the square roots of the first three diagonal entries of P.
            sigma = np.sqrt(np.diag(state.P)[:3])
            estimates[name].append((*state.x[:3], *sigma))

    # eskf Dispatcher steps every filter thru the events in time order and calls collect at each 50hz scoring tick.
    eskf.Dispatcher(settings, collect).replay(events)
    return np.asarray(ticks), estimates


def save_results(drive_dir, tables, summary):
    """(None) Write one trace CSV per config and a summary.csv for one drive.

    Args:
        drive_dir: pathlib.Path folder for this drive, created if missing.
        tables: {config: array} from eskf.compare, one row per scoring tick.
        summary: rows of (config, n_samples, pos RMSE m, heading RMSE deg, final error m).
    """
    drive_dir.mkdir(parents=True, exist_ok=True)
    for name, table in tables.items():
        np.savetxt(drive_dir / f'{name}.csv', table, delimiter=',', header=TRACE_COLUMNS, comments='')

    with open(drive_dir / 'summary.csv', 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(SUMMARY_COLUMNS)
        writer.writerows(summary)


# small helper, yaw comes from our Lab4 work.
def pose_row(msg):
    """(tuple) Turn an Odometry msg into a (t,x,y,yaw) row.

    Args:
        msg: nav_msgs/Odometry
    Returns:
        time in seconds, position in metres and yaw in radians
    """
    pose = msg.pose.pose
    t = eskf.timestamp(msg.header.stamp)/eskf.NS
    return t, pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation)


def read_bag(bag):
    """(tuple) Read one recorded drive into filter inputs and comparison poses.

    Args:
        bag: pathlib.Path to a bag folder
    Returns:
        events: (stamp_ns, kind, values) tuples from eskf.decode, for the filters.
        poses: {'odom': rows, 'truth': rows} of (t, x, y, yaw), for scoring only.
    """
    # same reader setup as Lab 4 assignment 9 (analyze_eval_run.py)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))

    # skip /clock and /tb3/ground_truth/pose, which not used for scoring.
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS)))

    events = [] # what the filters may see
    poses = {name: [] for name in POSE_TOPICS} # kept aside for scoring only
    while reader.has_next():
        # the third value is the recorder's receive time; timing comes from header stamps.
        topic, raw, _ = reader.read_next()
        name, msg_type = TOPICS[topic]
        msg = deserialize_message(raw, msg_type)
        if name in poses:
            poses[name].append(pose_row(msg))
        else:
            events.append(eskf.decode(name, msg))
    return events, poses


def main():
    share = get_package_share_path('prob_rob_labs')
    parser = argparse.ArgumentParser(description='Replay recorded turtlebot3 drives thru the ESKF configs')
    parser.add_argument('bag', type=Path, nargs='?', default=share / 'reference_ros_bag',
                        help='one bag folder, or a folder of bag folders '
                             '(default: all bundled drives)')
    parser.add_argument('--out', type=Path,
                        help='write only the per-drive CSVs to this folder and skip the report '
                             '(default: submission/final_project/data/runs)')
    args = parser.parse_args()

    root = args.bag.expanduser().resolve()

    bags = find_bags(root)
    if not bags:
        parser.error(f'no bags found in {root}')
    # Filter settings: noise values, motion models and the six configurations.
    settings = yaml.safe_load((share / 'config' / 'final_project.yaml').read_text())

    # with --out: CSVs only, so test runs never touch the submission. without it: write
    # into the submission folder, and a full run over the bundled bags also rebuilds the
    # combined CSV, the ZIP archive and the five figures (report.py).
    if args.out is not None:
        out = args.out.expanduser().resolve()
        submission = None
    else:
        submission = find_submission(share)
        out = submission / 'data/runs'
    full_report = submission is not None and root == (share / 'reference_ros_bag').resolve()
    if full_report and {bag.name for bag in bags} != set(report.DRIVES):
        parser.error('the bundled drive list changed; rebuild the package or use --out')
    print(f'Output folder: {out}')

    for bag in bags:
        events, poses = read_bag(bag)
        t, estimates = run_filters(events, settings)
        tables, summary = eskf.compare(t, estimates, poses, settings['max_gap_s'])
        save_results(out/bag.name, tables, summary)

        # print out the summary of the run
        print(f'\n{bag.name}   {len(t)} samples -> {out/bag.name}')
        print(f'{"config":<12}{"pos RMSE [m]":>14}{"heading RMSE [deg]":>20}{"final [m]":>12}')
        for name, _, pos, heading, final in summary:
            print(f'{name:<12}{pos:14.6f}{heading:20.6f}{final:12.6f}')

    # report.py reads the per-drive CSVs back, so it runs once after every drive is done.
    if full_report:
        report.export(out, submission)


if __name__ == '__main__':
    main()
