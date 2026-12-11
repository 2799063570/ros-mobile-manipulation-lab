#!/usr/bin/env python3
"""Plot one paired execution from saved six-axis controller feedback, offline."""

import argparse
import csv
import math
from pathlib import Path

from aubo_thesis_experiments.paired_joints import FIELDS, JOINTS, METHODS, read_json


def load_run(pair, method, run_id):
    if not run_id or run_id in ('.', '..') or Path(run_id).name != run_id or '\\' in run_id:
        raise ValueError('each run ID must be one directory name')
    run = pair / method / 'executions' / run_id
    status = read_json(run / 'execution_status.json')
    if not status['success']:
        raise ValueError(f'{method}/{run_id}: the selected execution did not complete')
    if not status.get('feedback_covers_motion'):
        raise ValueError(f'{method}/{run_id}: feedback is missing near the beginning or end of the move')
    with (run / 'feedback.csv').open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(FIELDS):
            raise ValueError(f'{method}/{run_id}: unexpected feedback schema')
        rows = [{key: float(row[key]) for key in FIELDS if key != 'source_stamp_ns'} for row in reader]
    if len(rows) < 2 or len(rows) != status['samples']:
        raise ValueError(f'{method}/{run_id}: missing feedback samples')
    if not all(math.isfinite(value) for row in rows for value in row.values()):
        raise ValueError(f'{method}/{run_id}: nonfinite feedback values')
    times = [row['time_s'] for row in rows]
    if times[0] < 0 or any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError(f'{method}/{run_id}: invalid elapsed times')
    return rows


def split_gaps(rows):
    segments = [[]]
    for row in rows:
        last = segments[-1]
        if last and row['time_s'] - last[-1]['time_s'] > 0.25:
            segments.append([])
        segments[-1].append(row)
    return segments


def plot(data, output, language):
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MaxNLocator

    preferences = ('Noto Sans CJK SC', 'Source Han Sans SC', 'Microsoft YaHei', 'SimHei', 'WenQuanYi Zen Hei')
    available = {font.name for font in font_manager.fontManager.ttflist}
    chinese_font = next((name for name in preferences if name in available), None)
    chinese = language == 'zh' or (language == 'auto' and chinese_font is not None)
    if chinese and not chinese_font:
        raise ValueError('Chinese fonts are unavailable; install Noto Sans CJK SC or select --language en')
    font = chinese_font if chinese else 'DejaVu Sans'
    titles = (('肩关节', '上臂关节', '前臂关节', '腕关节 1', '腕关节 2', '腕关节 3') if chinese
              else ('Shoulder', 'Upper arm', 'Forearm', 'Wrist 1', 'Wrist 2', 'Wrist 3'))
    quantities = ('期望', '实测') if chinese else ('Desired', 'Measured')
    axis_title = '执行时间（s）' if chinese else 'Execution time (s)'
    colors = ('#2469A4', '#C75814')
    styles = ('-', (0, (3, 2)))
    settings = {'font.family': font, 'font.size': 8, 'axes.spines.top': False,
                'axes.spines.right': False, 'axes.linewidth': 0.6, 'svg.fonttype': 'none',
                'pdf.fonttype': 42, 'pdf.use14corefonts': False}
    with mpl.rc_context(settings):
        fig, axes = plt.subplots(3, 2, sharex=True, figsize=(183 / 25.4, 122 / 25.4))
        fig.subplots_adjust(left=0.095, right=0.98, bottom=0.12, top=0.85, wspace=0.31, hspace=0.54)
        handles = [Line2D([], [], color=color, linestyle=style, linewidth=1.2, label=f'{name} · {quantity}')
                   for color, name in zip(colors, ('NSG', 'RRT-Connect'))
                   for style, quantity in zip(styles, quantities)]
        fig.legend(handles=handles, loc='upper center', bbox_to_anchor=(0.51, 0.98),
                   ncol=4, frameon=False, handlelength=2.4, columnspacing=1.5)
        x_max = max(rows[-1]['time_s'] for rows in data.values())
        for index, (axis, joint, title) in enumerate(zip(axes.flat, JOINTS, titles)):
            for method, color in zip(METHODS, colors):
                for segment in split_gaps(data[method]):
                    times = [row['time_s'] for row in segment]
                    for series, style in zip(('desired', 'actual'), styles):
                        axis.plot(times, [row[f'{joint}_{series}_rad'] for row in segment],
                                  color=color, linestyle=style, linewidth=1.15,
                                  marker='.' if len(segment) == 1 else None, markersize=2)
            axis.set_title(title, fontsize=9, pad=4)
            axis.text(-0.13, 1.06, chr(ord('a') + index), transform=axis.transAxes,
                      fontsize=9, fontweight='bold', va='baseline')
            axis.set_ylabel('rad', labelpad=2)
            axis.set_xlim(0, x_max * 1.015)
            axis.xaxis.set_major_locator(MaxNLocator(nbins=5))
            axis.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
            axis.ticklabel_format(axis='y', useOffset=False, style='plain')
            axis.grid(color='#e1e6eb', linewidth=0.55)
            axis.set_axisbelow(True)
            axis.tick_params(labelsize=7, length=2.5, width=0.6)
        fig.supxlabel(axis_title, x=0.54, y=0.035, fontsize=8)
        for suffix, options in (('svg', {}), ('pdf', {}), ('png', {'dpi': 300}), ('tiff', {'dpi': 600})):
            fig.savefig(output / f'joint_comparison.{suffix}', **options)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pair', type=Path)
    parser.add_argument('--nsg-run', required=True)
    parser.add_argument('--rrt-run', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--language', choices=('auto', 'zh', 'en'), default='auto')
    args = parser.parse_args()
    runs = dict(zip(METHODS, (args.nsg_run, args.rrt_run)))
    try:
        data = {method: load_run(args.pair, method, run_id) for method, run_id in runs.items()}
        import matplotlib
        args.output.mkdir(parents=True, exist_ok=False)
        plot(data, args.output, args.language)
        with (args.output / 'source_data.csv').open('x', newline='', encoding='utf-8') as stream:
            writer = csv.writer(stream)
            writer.writerow(('pair_id', 'method', 'run_id', *FIELDS))
            for method, run_id in runs.items():
                source = args.pair / method / 'executions' / run_id / 'feedback.csv'
                with source.open(newline='', encoding='utf-8') as feedback:
                    reader = csv.reader(feedback)
                    next(reader)
                    writer.writerows((args.pair.name, method, run_id, *row) for row in reader)
    except (OSError, ValueError, ImportError, KeyError) as error:
        parser.exit(2, f'{error}\n')


if __name__ == '__main__':
    main()
