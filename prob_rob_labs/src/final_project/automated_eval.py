"""Offline replay of the bundled final-project rosbags.

AI disclosure: Claude was used as a discussion peer to explain the structure and the
ROS 2 APIs. The program logic is handwritten.
"""
import argparse
import csv
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_path

from . import report
from .replay_study import compare, run_filters
from .ros_sensor_helper import read_bag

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



def save_results(drive_dir, tables, summary):
    """(None) Write one trace CSV per config and a summary.csv for one drive.

    Args:
        drive_dir: pathlib.Path folder for this drive, created if missing.
        tables: {config: array} from compare, one row per scoring tick.
        summary: rows of (config, n_samples, pos RMSE m, heading RMSE deg, final error m).
    """
    drive_dir.mkdir(parents=True, exist_ok=True)
    for name, table in tables.items():
        np.savetxt(drive_dir / f'{name}.csv', table, delimiter=',', header=TRACE_COLUMNS, comments='')

    with open(drive_dir / 'summary.csv', 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(SUMMARY_COLUMNS)
        writer.writerows(summary)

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
        tables, summary = compare(t, estimates, poses, settings['max_gap_s'])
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
