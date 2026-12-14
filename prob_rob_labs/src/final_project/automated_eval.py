"""Handwritten offline replay of the bundled final-project rosbags (work in progress).

AI disclosure: Claude was used as a discussion peer to explain the structure and the
ROS 2 APIs. The program logic is handwritten.
"""
import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_path


def find_bags(root):
    """(list) Return root if it is a bag folder, else the bag folders directly inside it."""
    if (root / 'metadata.yaml').is_file():
        return [root]
    return sorted(meta.parent for meta in root.glob('*/metadata.yaml'))


def main():
    share = get_package_share_path('prob_rob_labs')
    parser = argparse.ArgumentParser(description='Replay recorded turtlebot3 drives thru the ESKF configs')
    parser.add_argument('bag', type=Path, nargs='?', default=share / 'reference_ros_bag',
                        help='one bag folder, or a folder of bag folders '
                             '(default: all bundled drives)')
    parser.add_argument('--out', type=Path, default=Path.home() / 'eskf_lab_results',
                        help='where to write the CSVs (default: ~/eskf_lab_results)')
    args = parser.parse_args()

    root = args.bag.expanduser().resolve()
    out = args.out.expanduser().resolve()

    bags = find_bags(root)
    if not bags:
        parser.error(f'no bags found in {root}')
    print(f'Output folder: {out}')
    for bag in bags:
        print(f'{bag.name}: {bag}')


if __name__ == '__main__':
    main()
