#!/usr/bin/env python3
"""Plot one or both forward executions from saved six-axis controller feedback."""

import argparse
import csv
from pathlib import Path

from aubo_thesis_experiments.paired_joints import (
    DEFAULT_PLOT_WIDTH_MM, FIELDS, JOINTS, METHODS, PLOT_TYPES, TCP_ERROR_FIELDS,
    joint_tracking_metrics, load_run, plot_size_mm, read_json, save_figures, tcp_position_errors, trajectory_metrics,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pair', type=Path)
    parser.add_argument('--nsg-run')
    parser.add_argument('--rrt-run')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--language', choices=('auto', 'zh', 'en'), default='auto')
    parser.add_argument('--plot', choices=PLOT_TYPES, default='trajectory')
    parser.add_argument('--width-mm', type=float, default=DEFAULT_PLOT_WIDTH_MM,
                        help='figure width in mm (default: %(default)s)')
    parser.add_argument('--height-mm', type=float, help='figure height in mm (default depends on plot type)')
    args = parser.parse_args()
    runs = {method: run for method, run in zip(METHODS, (args.nsg_run, args.rrt_run)) if run}
    if not runs:
        parser.error('provide --nsg-run, --rrt-run, or both')
    try:
        width_mm, height_mm = plot_size_mm(args.plot, args.width_mm, args.height_mm)
        data = {method: load_run(args.pair, method, run_id) for method, run_id in runs.items()}
        import matplotlib
        plot_data = data
        if args.plot == 'tcp_error':
            manifest = read_json(args.pair / 'pair.json')
            plot_data = tcp_position_errors(data, manifest.get('robot_config', {}).get('robot_description'))
        args.output.mkdir(parents=True, exist_ok=False)
        save_figures(plot_data, args.output, args.language, args.plot, width_mm=width_mm, height_mm=height_mm)
        if args.plot == 'tcp_error':
            with (args.output / 'tcp_position_error.csv').open('x', newline='', encoding='utf-8') as stream:
                writer = csv.DictWriter(stream, fieldnames=('method', 'run_id', 'time_s', *TCP_ERROR_FIELDS))
                writer.writeheader()
                for method, rows in plot_data.items():
                    writer.writerows(dict(method=method, run_id=runs[method], **row) for row in rows)
        with (args.output / 'source_data.csv').open('x', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(('pair_id', 'method', 'run_id', *FIELDS))
            for method, run_id in runs.items():
                source = args.pair / method / 'executions' / run_id / 'feedback.csv'
                with source.open(newline='', encoding='utf-8') as feedback:
                    reader = csv.reader(feedback)
                    next(reader)
                    writer.writerows((args.pair.name, method, run_id, *row) for row in reader)
        with (args.output / 'tracking_metrics.csv').open('x', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(('method', 'run_id', 'joint', 'samples', 'rmse_rad', 'peak_abs_error_rad'))
            for method, rows in data.items():
                for joint in JOINTS:
                    writer.writerow((method, runs[method], joint, len(rows), *joint_tracking_metrics(rows, joint)))
        with (args.output / 'trajectory_metrics.csv').open('x', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            fields = ('command_duration_s', 'planned_joint_length_rad', 'timed_joint_length_rad',
                      'command_jerk_rms_rad_s3', 'planning_wall_s', 'tracking_rmse_rad', 'tracking_peak_abs_rad',
                      'final_error_max_rad', 'samples')
            writer.writerow(('method', 'run_id', *fields))
            for method, run_id in runs.items():
                metrics = trajectory_metrics(args.pair, method, run_id, data[method])
                writer.writerow((method, run_id, *(metrics[key] for key in fields)))
    except (OSError, ValueError, ImportError, KeyError) as error:
        parser.exit(2, f'{error}\n')


if __name__ == '__main__':
    main()
