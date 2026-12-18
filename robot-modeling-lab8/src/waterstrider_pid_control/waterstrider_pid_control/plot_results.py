"""Render comparisons using only CSV samples recorded from odometry."""

import argparse
import csv
from math import degrees, sqrt
from pathlib import Path
from statistics import mean

from .control import SIDES, TURN


def read_rows(directory, name):
    with (directory / f'{name}.csv').open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def values(rows, field):
    return [float(row[field]) for row in rows]


def rms(series):
    return sqrt(mean(value ** 2 for value in series)) if series else None


def local_coordinates(x, y, desired):
    """Align the plots at the measured initial position and first desired edge."""
    x0, y0 = float(desired[0]['x_m']), float(desired[0]['y_m'])
    dx, dy = float(desired[1]['x_m']) - x0, float(desired[1]['y_m']) - y0
    length = (dx ** 2 + dy ** 2) ** 0.5
    ux, uy = dx / length, dy / length
    return ([(x_i - x0) * ux + (y_i - y0) * uy for x_i, y_i in zip(x, y)],
            [-(x_i - x0) * uy + (y_i - y0) * ux for x_i, y_i in zip(x, y)])


def summarize(directory, samples, events, settings):
    legs = [row for row in samples if row['phase'] == 'leg']
    result = {
        'run': directory.name,
        'mode': settings['mode'],
        'finished': any(row['event'] == 'done' for row in events),
        'planned_side_m': settings['side_length'],
        'nominal_turn_deg': round(degrees(TURN)),
        'duration_s': samples[-1]['elapsed_s'],
        'heading_rmse_deg': rms([degrees(value) for value in values(legs, 'heading_error_rad')]),
        'cross_track_rmse_m': rms(values(legs, 'cross_track_m')),
        'cross_track_max_abs_m': max(map(abs, values(legs, 'cross_track_m')), default=None),
        'closure_m': '',
    }
    for leg in range(1, SIDES + 1):
        for metric in ('side_chord_m', 'side_travel_m', 'turn_deg'):
            result[f'{metric}_{leg}'] = ''
    for row in events:
        leg = row['leg']
        for field in ('side_chord_m', 'side_travel_m', 'turn_deg'):
            if row[field]:
                result[f'{field}_{leg}'] = row[field]
        if row['closure_m']:
            result['closure_m'] = row['closure_m']
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path, help='Run directories containing the CSV files')
    parser.add_argument('--out', type=Path, default=Path('results/plots'))
    args = parser.parse_args()
    runs = []
    for directory in args.runs:
        samples = read_rows(directory, 'samples')
        if not samples:
            parser.error(f'{directory}: no odometry samples')
        events = read_rows(directory, 'events')
        desired = read_rows(directory, 'desired')
        settings = {row['parameter']: row['value'] for row in read_rows(directory, 'settings')}
        runs.append((samples, desired, summarize(directory, samples, events, settings)))

    try:
        import matplotlib
        matplotlib.use('Agg')
        from matplotlib import pyplot as plt
    except ImportError:
        parser.exit(1, 'Install python3-matplotlib in the container to render the CSV plots.\n')

    args.out.mkdir(parents=True, exist_ok=True)
    route, map_ax = plt.subplots(figsize=(8, 6), constrained_layout=True)
    signals, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True, constrained_layout=True)
    for index, (samples, desired, summary) in enumerate(runs):
        label = f"{summary['mode']} {index + 1}"
        if not summary['finished']:
            label += ' (прерван)'
        color = f'C{index % 10}'
        map_ax.plot(*local_coordinates(values(samples, 'x_m'), values(samples, 'y_m'), desired),
                    color=color, label=label)
        map_ax.plot(*local_coordinates(values(desired, 'x_m'), values(desired, 'y_m'), desired),
                    color='0.35', linestyle='--', label=f"Задание {summary['planned_side_m']} м"
                    if summary['planned_side_m'] not in
                    [run[2]['planned_side_m'] for run in runs[:index]] else '_nolegend_')
        elapsed = values(samples, 'elapsed_s')
        axes[0].plot(elapsed, [degrees(value) for value in values(samples, 'heading_error_rad')],
                     color=color, label=label)
        axes[1].plot(elapsed, [float(row['cross_track_m']) if row['phase'] == 'leg' else float('nan')
                              for row in samples], color=color, label=label)
        axes[2].plot(elapsed, values(samples, 'yaw_command'), color=color, label=label)
        if summary['mode'] == 'pid':
            pid = [float(row['pid_output']) if row['pid_output'] else float('nan') for row in samples]
            axes[2].plot(elapsed, pid, color=color, linestyle=':', label=f'{label}, выход PID')

    map_ax.set(xlabel='Вдоль первой стороны, м', ylabel='Слева от первой стороны, м',
               title='Заданная и измеренная траектории')
    map_ax.set_aspect('equal')
    map_ax.grid(alpha=0.25)
    map_ax.legend()
    axes[0].set_ylabel('Ошибка курса, °')
    axes[1].set_ylabel('Боковая ошибка, м')
    axes[2].set_ylabel('Команда поворота')
    axes[2].set_xlabel('Время симуляции от старта, с')
    for axis in axes:
        axis.grid(alpha=0.25)
        axis.legend()
    route.savefig(args.out / 'trajectory.png', dpi=180)
    signals.savefig(args.out / 'errors_and_control.png', dpi=180)
    summaries = [run[2] for run in runs]
    with (args.out / 'comparison.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summaries[0]))
        writer.writeheader()
        writer.writerows(summaries)
