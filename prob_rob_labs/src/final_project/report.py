"""AI-assisted visualization and export of the lab package's own replay CSVs.

This is purely fancy vizualization stuff for our data"""

import csv
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
import numpy as np

DRIVES = {
    'demo': 'Figure eight · demo', 'figure8_a': 'Figure eight · A', 'figure8_b': 'Figure eight · B',
    'lab5_a': 'Lab 5 sweep · A', 'lab5_b': 'Lab 5 sweep · B',
    'square_off_a': 'Square · off · A', 'square_off_b': 'Square · off · B',
    'square_slip_a': 'Square · slip · A', 'square_slip_b': 'Square · slip · B',
}
KEYS = ('enc_cv', 'imu_cv', 'encimu_cv', 'enc_cmd', 'imu_cmd', 'encimu_cmd', 'odom')
LABEL = {'enc': 'Encoders', 'imu': 'IMU', 'encimu': 'Encoders + IMU', 'odom': '/odom', 'truth': 'Gazebo truth'}
INK = '#152E45'
COLOR = {'enc': '#295CA5', 'imu': '#C15114', 'encimu': '#00816D', 'odom': '#747789', 'truth': INK}
MEASURES = ('ate_rmse_m', 'heading_rmse_deg')
plt.rcParams.update({
    'font.size': 9, 'text.color': INK, 'axes.labelcolor': INK, 'xtick.color': INK, 'ytick.color': INK,
    'axes.titlecolor': INK, 'axes.titlesize': 10, 'axes.titleweight': 'bold', 'axes.linewidth': .65,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.edgecolor': '#8595A0',
    'xtick.labelsize': 8, 'ytick.labelsize': 8, 'axes.axisbelow': True, 'axes.grid': True,
    'grid.color': '#DEE5EB', 'grid.linewidth': .6, 'pdf.fonttype': 42, 'legend.frameon': False,
    'legend.fontsize': 9, 'legend.handletextpad': .45, 'legend.columnspacing': 1.3,
    'lines.solid_capstyle': 'round', 'savefig.facecolor': 'white',
})

def key_legend(fig, keys):
    handles = [Line2D([], [], lw=1.7, color=COLOR[k], label=LABEL[k],
                      ls='--' if k in ('truth', 'odom') else '-') for k in keys]
    fig.legend(handles=handles, ncol=len(keys), loc='upper center', bbox_to_anchor=(.5, 1.0))


def trajectories(s):
    fig, axes = plt.subplots(1, 3, figsize=(7.7, 3.06))
    fig.subplots_adjust(left=.069, right=.99, bottom=.16, top=.80, wspace=.31)
    groups = [('IMU without commands', ['imu_cv']), ('Without commands', ['enc_cv', 'encimu_cv']),
              ('With commands', ['enc_cmd', 'imu_cmd', 'encimu_cmd'])]
    for ax, (title, keys) in zip(axes, groups):
        for key in keys:
            a = s['demo', key]
            ax.plot(a['x'], a['y'], color=COLOR[key.split('_')[0]], lw=1.35)
        ax.plot(a['gx'], a['gy'], color=INK, ls='--', lw=1.02)
        ax.set(xlabel='x (m)', ylabel='y (m)', title=title)
        ax.set_aspect('equal', adjustable='datalim')
        ax.margins(.09)
        ax.locator_params(nbins=5)
    key_legend(fig, ['truth', 'enc', 'imu', 'encimu'])
    return fig


def errors(s):
    fig, axes = plt.subplots(2, 2, sharex=True, figsize=(7.8, 4.22))
    fig.subplots_adjust(left=.099, right=.985, top=.85, bottom=.11, hspace=.34, wspace=.30)
    panels = [
        ('Without commands', ('odom', 'enc_cv', 'encimu_cv'), 'Position error (mm)'),
        ('IMU without commands', ('imu_cv',), 'Position error (m)'),
        ('With commands', ('odom', 'enc_cmd', 'imu_cmd', 'encimu_cmd'), 'Position error (mm)'),
        ('Heading with IMU measurements', ('imu_cv', 'imu_cmd', 'encimu_cv', 'encimu_cmd'), 'Heading error (°)'),
    ]
    for i, (ax, (title, keys, unit)) in enumerate(zip(axes.flat, panels)):
        for key in keys:
            a = s['demo', key]
            t = a['t'] - a['t'][0]
            y = np.degrees(a['etheta']) if i == 3 else a['epos'] * (1 if i == 1 else 1000)
            dashed = key == 'odom' or (i == 3 and key.endswith('_cmd'))
            ax.plot(t, y, color=COLOR[key.split('_')[0]], lw=1.22, ls='--' if dashed else '-')
        ax.set(xlim=(0, t[-1]), ylabel=unit, title=title)
        if i >= 2:
            ax.set_xlabel('Elapsed time (s)')
        if i == 1:
            j = np.argmax(y)
            ax.plot(t[j], y[j], 'o', ms=3.7, color=COLOR['imu'])
            ax.text(.04, .85, f'Peak   {y[j]:.2f} m', transform=ax.transAxes, color=COLOR['imu'])
    key_legend(fig, ['enc', 'imu', 'encimu', 'odom'])
    return fig


def uncertainty(s):
    a = s['demo', 'encimu_cv']
    t = a['t'] - a['t'][0]
    fig, axes = plt.subplots(1, 2, figsize=(7.8, 2.30), sharey=True)
    fig.subplots_adjust(left=.085, right=.985, top=.84, bottom=.22, wspace=.11)
    for ax, k in zip(axes, ('x', 'y')):
        band = 3000 * a['s' + k]
        ax.fill_between(t, -band, band, color='#CCE9E5', lw=0)
        for side in (band, -band):
            ax.plot(t, side, '--', color=COLOR['encimu'], lw=.92)
        ax.plot(t, 1000 * a['e' + k], color=INK, lw=1.35)
        ax.set(xlim=(0, t[-1]), title=f'{k} error and ±3σ', xlabel='Elapsed time (s)')
    axes[0].set_ylabel('Signed error (mm)')
    return fig


def square(rows, s):
    fig, axes = plt.subplots(1, 2, figsize=(7.8, 3.38), gridspec_kw={'width_ratios': [1, 1.28]})
    fig.subplots_adjust(left=.08, right=.98, top=.82, bottom=.17, wspace=.32)
    ax, chart = axes
    for key in ('enc_cv', 'encimu_cv'):
        a = s['square_slip_b', key]
        color = COLOR[key.split('_')[0]]
        ax.plot(a['x'], a['y'], color=color, lw=1.6)
        ax.plot(a['x'][-1], a['y'][-1], 'o', ms=4, color=color)
    ax.plot(a['gx'], a['gy'], '--', lw=1.2, color=INK)
    ax.set(xlabel='x (m)', ylabel='y (m)', title='Slip enabled · B')
    ax.set_aspect('equal', adjustable='datalim')
    names = [drive for drive in DRIVES if drive.startswith('square_')]
    for offset, key in [(-.17, 'enc_cv'), (.17, 'encimu_cv')]:
        values = [1000 * float(rows[d, key]['ate_rmse_m']) for d in names]
        bars = chart.bar(np.arange(4) + offset, values, width=.32, color=COLOR[key.split('_')[0]])
        chart.bar_label(bars, fmt='%.1f', padding=2, fontsize=8)
    chart.set_xticks(range(4), ['Off · A', 'Off · B', 'Slip · A', 'Slip · B'])
    chart.set(ylabel='Position RMSE (mm)', title='Square drives without commands')
    chart.margins(y=.18)
    chart.xaxis.grid(False)
    key_legend(fig, ['truth', 'enc', 'encimu'])
    return fig


def grid(rows):
    fig, axes = plt.subplots(2, figsize=(8.6, 7.85))
    fig.subplots_adjust(left=.025, right=.985, bottom=.062, top=.99, hspace=.10)
    for ax, field, title in zip(axes, MEASURES, ('Position RMSE (m)', 'Heading RMSE (°)')):
        ax.set(xlim=(-2.9, 6.5), ylim=(8.55, -3.6))
        ax.axis('off')
        ax.text(-2.82, -2.85, title, fontsize=13, weight='bold')
        for j, name in [(1, 'Without commands'), (4, 'With commands'), (6, 'Stock')]:
            ax.text(j, -1.94, name, ha='center', color='#31597A', fontsize=10, weight='bold')
        ax.text(-2.82, -.93, 'Recording', weight='bold')
        for j, name in enumerate(['Encoders', 'IMU', 'Both'] * 2 + ['/odom']):
            ax.text(j, -.93, name, ha='center')
        for i, (drive, name) in enumerate(DRIVES.items()):
            if i % 2 == 0:
                ax.axhspan(i - .5, i + .5, color='#F0F4F7', lw=0)
            ax.text(-2.82, i, name, va='center', fontsize=9.5)
            values = [float(rows[drive, k][field]) for k in KEYS]
            for j, value in enumerate(values):
                best = value == min(values)
                if best:
                    ax.add_patch(Rectangle((j - .49, i - .48), .98, .96, color=COLOR['encimu'], lw=0))
                ax.text(j, i, f'{value:.5f}' if value < 1 else f'{value:.4f}',
                        color='white' if best else INK, weight='bold' if best else 'normal',
                        ha='center', va='center', fontsize=9)
        ax.vlines([2.5, 5.5], -2.42, 8.5, color='#BCCAD6', lw=.7)
        ax.hlines([-.5, 2.5, 4.5, 6.5, 8.5], -2.9, 6.5, color='#BCCAD6', lw=.7)
    fig.text(.03, .022, 'Teal marks the lowest error in each row. Both = encoders + IMU. Each row is one recorded drive.')
    return fig


def export(runs, submission):
    rows, series = {}, {}
    data, figures = submission / 'data', submission / 'figures'
    figures.mkdir(parents=True, exist_ok=True)

    with TemporaryDirectory(dir=submission) as folder:
        stage = Path(folder)
        archive = stage / 'replay_results.zip'
        with ZipFile(archive, 'w') as bundle:
            for drive in DRIVES:
                with (runs / drive / 'summary.csv').open(newline='') as stream:
                    records = list(csv.DictReader(stream))
                if len(records) != len(KEYS) or {r['config'] for r in records} != set(KEYS):
                    raise ValueError(f'Unexpected configurations for {drive}. Use --out for custom trials.')
                for row in records:
                    rows[drive, row['config']] = {'bag': drive, **row}

                for key in (*KEYS, 'summary'):
                    path = runs / drive / (key + '.csv')
                    entry = ZipInfo(f'{drive}/{key}.csv')
                    bundle.writestr(entry, path.read_bytes(), compress_type=ZIP_DEFLATED)
                    if drive in ('demo', 'square_slip_b') and key != 'summary':
                        series[drive, key] = np.genfromtxt(path, delimiter=',', names=True)

        summary = stage / 'nominal_replay.csv'
        with summary.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(next(iter(rows.values()))))
            writer.writeheader()
            writer.writerows(rows.values())

        charts = {'trajectories': trajectories(series), 'errors': errors(series),
                  'uncertainty': uncertainty(series), 'square_slip': square(rows, series),
                  'nominal_replay': grid(rows)}
        for name, fig in charts.items():
            fig.savefig(stage / (name + '.pdf'), metadata={'CreationDate': None})
            plt.close(fig)

        for path in stage.iterdir():
            destination = figures if path.suffix == '.pdf' else data
            path.replace(destination / path.name)

    print(f'     Data   {data}')
    print(f'  Figures   {figures}')
    print(f'Complete    {len(DRIVES)} drives, {len(rows)} comparisons, {len(charts)} figures')
