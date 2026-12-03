#!/usr/bin/env python3
"""Plot Lab 6 EKF errors from the CSV written by ekf_pose_error (csv_path:=...).

Usage:
  python3 plot_errors.py ekf.csv                      -> err_plot.png
  python3 plot_errors.py ekf.csv odom_only.csv        -> err_plot.png + err_compare.png
  python3 plot_errors.py ekf.csv --out figs
"""
import argparse
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def load(path):
    d = np.genfromtxt(path, delimiter=',', names=True)
    d = {k: d[k] for k in d.dtype.names}
    d['t'] = d['t'] - d['t'][0]
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('ekf_csv')
    ap.add_argument('odom_csv', nargs='?')
    ap.add_argument('--out', default='.')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    e = load(a.ekf_csv)
    fig, ax = plt.subplots(4, 1, figsize=(9, 9), sharex=True)
    for axis, err, sig, label in ((ax[0], 'ex', 'sx', 'x error [m]'),
                                  (ax[1], 'ey', 'sy', 'y error [m]'),
                                  (ax[2], 'etheta', 'sth', 'heading error [rad]')):
        axis.plot(e['t'], e[err], label='EKF error')
        axis.fill_between(e['t'], -3 * e[sig], 3 * e[sig], alpha=0.2, color='gray', label=r'$\pm3\sigma$')
        axis.set_ylabel(label); axis.grid(True)
    ax[0].legend(loc='upper right')
    ax[3].plot(e['t'], e['epos']); ax[3].set_ylabel('position error [m]'); ax[3].grid(True)
    ax[3].set_xlabel('time [s]')
    fig.suptitle('EKF error vs. ground truth'); fig.tight_layout()
    fig.savefig(os.path.join(a.out, 'err_plot.png'), dpi=150)

    if a.odom_csv:
        o = load(a.odom_csv)
        fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=False)
        ax[0].plot(o['t'], o['epos'], label='odometry only (no updates)')
        ax[0].plot(e['t'], e['epos'], label='EKF with measurements')
        ax[0].set_ylabel('position error [m]'); ax[0].set_xlabel('time [s]'); ax[0].legend(); ax[0].grid(True)
        ax[1].plot(o['t'], np.abs(o['etheta']), label='odometry only')
        ax[1].plot(e['t'], np.abs(e['etheta']), label='EKF')
        ax[1].set_ylabel('|heading error| [rad]'); ax[1].set_xlabel('time [s]'); ax[1].legend(); ax[1].grid(True)
        fig.tight_layout(); fig.savefig(os.path.join(a.out, 'err_compare.png'), dpi=150)
        for name, d in (('odometry only', o), ('EKF', e)):
            print(f"{name:14s} max pos err {d['epos'].max():.3f} m | RMS {np.sqrt(np.mean(d['epos']**2)):.3f} m | final {d['epos'][-1]:.3f} m")
    else:
        print(f"EKF max pos err {e['epos'].max():.3f} m | RMS {np.sqrt(np.mean(e['epos']**2)):.3f} m")


if __name__ == '__main__':
    main()
