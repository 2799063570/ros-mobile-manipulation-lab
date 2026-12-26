"""Offline E5 tracking audit. Never contacts ROS or modifies the source runs."""

import csv
import hashlib
import json
import math
import random
from collections import Counter, defaultdict
from pathlib import Path
from statistics import mean, stdev

from .paired_joints import FIELDS, JOINTS, METHODS, duration_ns, export_feedback, read_json, save_json

PLAN = ('pair_id', 'stratum', 'repeat', 'method', 'run_id')
METRICS = ('samples', 'sse_rad2', 'rmse_rad', 'mae_rad', 'p95_abs_rad', 'max_abs_rad',
           'peak_over_rmse', 'sqrt2_compatible_4dp')
TRIAL = PLAN + ('outcome', 'usable', 'paired', 'reason', 'source', 'goal_id', 'samples',
                'duration_s', 'first_s', 'last_s', 'max_gap_s', 'moveit_action_state',
                'controller_code', 'controller_text', 'source_sha256', 'status_sha256',
                'stage', 'goal_sent', 'started_wall', 'ended_wall')


def write_table(path, fields, records):
    with path.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)


def make_schedule(easy=5, hard=5, repeats=3, seed=42):
    if min(easy, hard) < 0 or easy + hard == 0 or repeats < 1:
        raise ValueError('choose at least one scene and one repetition')
    scenes = [(label, f'{label}{i+1:02d}') for label, count in [('easy', easy), ('hard', hard)]
              for i in range(count)]
    rng = random.Random(seed)
    rng.shuffle(scenes)
    # Keep repetitions together at a fixed setup. Alternate the first method.
    for index, (label, pair) in enumerate(scenes):
        for rep in range(1, repeats + 1):
            order = METHODS if (index + rep) % 2 else METHODS[::-1]
            for method in order:
                yield dict(zip(PLAN, (pair, label, str(rep), method, f'r{rep:02d}')))


def load_schedule(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != list(PLAN):
            raise ValueError('expected schedule header ' + ','.join(PLAN))
        rows = list(reader)
    if not rows:
        raise ValueError('empty schedule')
    runs, blocks, strata = set(), set(), {}
    for row in rows:
        if None in row or any(not x or x != x.strip() for x in row.values()):
            raise ValueError('empty or malformed schedule field')
        pair, rep, method, run = (row[k] for k in ('pair_id', 'repeat', 'method', 'run_id'))
        for name in (pair, run):
            if name in ('.', '..') or any(c in name for c in '/\\:'):
                raise ValueError('pair_id and run_id must be single directory names')
        if method not in METHODS or strata.setdefault(pair, row['stratum']) != row['stratum']:
            raise ValueError('unknown method or inconsistent stratum')
        if (pair, method, run) in runs or (pair, rep, method) in blocks:
            raise ValueError('duplicate run or duplicate method in one repetition')
        runs.add((pair, method, run))
        blocks.add((pair, rep, method))
    if any((p, r, m) not in blocks for p, r, _ in blocks for m in METHODS):
        raise ValueError('schedule both methods for every repetition, including missing runs')
    return rows


def describe(errors):
    """Nearest-rank absolute P95. No conversion between peak and RMS."""
    absolute = sorted(map(abs, errors))
    n = len(absolute)
    sse = math.fsum(x*x for x in absolute)
    rms, peak = math.sqrt(sse/n), absolute[-1]
    # Does rounding both measurements to four decimals permit a sqrt(2) ratio?
    compatible = abs(round(peak, 4) - math.sqrt(2)*round(rms, 4)) <= 0.00005*(1+math.sqrt(2))
    return dict(zip(METRICS, (n, sse, rms, math.fsum(absolute)/n, absolute[math.ceil(.95*n)-1],
                              peak, peak/rms if rms else None, compatible if round(rms, 4) else None)))


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def read_samples(path):
    rows = []
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream)
        if next(reader, []) != list(FIELDS):
            raise ValueError('unexpected E5 feedback columns')
        for values in reader:
            if len(values) != len(FIELDS):
                raise ValueError('incomplete feedback row')
            t, stamp = float(values[0]), int(values[1])
            q = tuple(map(float, values[2:]))
            if not all(map(math.isfinite, (t, *q))) or t < 0 or stamp <= 0:
                raise ValueError('nonfinite value or invalid timestamp')
            if rows and (t <= rows[-1][0] or stamp <= rows[-1][1]):
                raise ValueError('nonmonotonic controller time or source stamp')
            rows.append((t, stamp, *q))
    if len(rows) < 2:
        raise ValueError('fewer than two feedback samples')
    return rows


def recover_feedback(run, output):
    """Recover even when the original execution status is missing. No success inference."""
    timing_path = run.parents[1] / 'timing.json'
    timed = read_json(timing_path)['trajectory']['joint_trajectory']
    raw = run / 'controller.jsonl'
    output.mkdir(parents=True, exist_ok=False)
    with raw.open(encoding='utf-8') as stream:
        info = export_feedback((json.loads(line) for line in stream), timed, output / 'feedback.csv')
    info.update(command_duration_s=duration_ns(timed['points'][-1]['time_from_start']) / 1e9,
                timing_sha256=digest(timing_path), source_sha256=digest(raw))
    save_json(output / 'recovery.json', info)
    return info


def read_trial(root, output, row, gap, allow_csv):
    pair = root / row['pair_id']
    run = pair / row['method'] / 'executions' / row['run_id']
    status_path = run / 'execution_status.json'
    if not status_path.is_file():
        row.update(outcome='incomplete' if run.exists() else 'missing', reason='no execution_status.json')
        return
    row['status_sha256'] = digest(status_path)
    status = read_json(status_path)
    for name in ('stage', 'goal_sent', 'started_wall', 'ended_wall'):
        row[name] = status.get(name)
    if type(status['success']) is not bool:
        raise ValueError('invalid execution outcome')
    row['moveit_action_state'] = status.get('moveit_action_state')
    row['goal_id'] = status.get('goal_id', '')
    results = status.get('controller_results', [])
    if len(results) == 1:
        row['controller_code'] = results[0]['result']['error_code']
        row['controller_text'] = results[0]['result'].get('error_string', '')
    if not status['success']:
        row.update(outcome='failed', reason=status.get('error') or 'no reason recorded')
        return
    row['outcome'] = 'success'
    meta = read_json(pair / 'pair.json')
    if meta['use_sim_time'] is not False or meta['pair_id'] != row['pair_id']:
        raise ValueError('simulated clock or mismatched pair metadata')
    if status['moveit_action_state'] != 3 or status['moveit_result']['error_code']['val'] != 1:
        raise ValueError('inconsistent MoveIt status')
    if (len(results) != 1 or results[0]['status']['status'] != 3 or row['controller_code'] != 0
            or not row['goal_id'] or results[0]['status']['goal_id']['id'] != row['goal_id']):
        raise ValueError('inconsistent controller result or goal id')
    duration = float(status['command_duration_s'])
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError('invalid command duration')
    row['duration_s'] = duration
    raw, saved = run / 'controller.jsonl', run / 'feedback.csv'
    if raw.is_file():
        row['source'] = 'controller.jsonl'
        folder = output / 'recovered' / row['pair_id'] / row['method'] / row['run_id']
        info = recover_feedback(run, folder)
        row['source_sha256'] = info['source_sha256']
        if abs(info['command_duration_s'] - duration) > 1e-6:
            raise ValueError('timing.json duration mismatch')
        if info['goal_id'] != row['goal_id'] or info['controller_results'] != results:
            raise ValueError('raw controller goal/result differs from status')
        samples = read_samples(folder / 'feedback.csv')
        if saved.is_file() and samples != read_samples(saved):
            raise ValueError('saved feedback differs from raw log, inspect recovered copy')
    elif allow_csv and saved.is_file():
        row.update(source='csv_only', source_sha256=digest(saved))
        samples = read_samples(saved)
    else:
        raise ValueError('missing controller.jsonl (CSV-only input requires --allow-csv)')
    first, last = samples[0][0], samples[-1][0]
    largest = max(b[0]-a[0] for a, b in zip(samples, samples[1:]))
    row.update(samples=len(samples), first_s=first, last_s=last, max_gap_s=largest)
    if status['samples'] != len(samples):
        raise ValueError('sample count differs from status')
    if status['feedback_covers_motion'] is not True or first > gap or last < duration-gap or largest > gap + 1e-9:
        raise ValueError('incomplete feedback coverage or excessive gap')
    return samples


def joint_errors(samples):
    return {joint: [s[i+8] - s[i+2] for s in samples] for i, joint in enumerate(JOINTS)}


def summarize(trials, errors):
    for cohort in ('all_usable', 'paired'):
        for method in METHODS:
            chosen = [i for i in errors if trials[i]['method'] == method
                      and (cohort == 'all_usable' or trials[i]['paired'])]
            if not chosen:
                continue
            for joint in (*JOINTS, 'all_joints'):
                groups = [errors[i][joint] if joint in JOINTS else
                          [x for values in errors[i].values() for x in values] for i in chosen]
                rms = [describe(values)['rmse_rad'] for values in groups]
                yield dict(cohort=cohort, method=method, joint=joint, runs=len(groups),
                           pairs=len({trials[i]['pair_id'] for i in chosen}),
                           run_rmse_mean_rad=mean(rms), run_rmse_sd_rad=stdev(rms) if len(rms)>1 else None,
                           **describe(x for values in groups for x in values))


def analyze(root, schedule, output, gap=.25, allow_csv=False, figures=True):
    if not math.isfinite(gap) or gap <= 0:
        raise ValueError('max gap must be positive and finite')
    if not root.is_dir():
        raise ValueError('missing experiment root')
    plan = load_schedule(schedule)
    output.mkdir(parents=True, exist_ok=False)
    write_table(output / 'schedule.csv', PLAN, plan)
    trials, samples, errors, identities = [], {}, {}, defaultdict(list)
    for i, item in enumerate(plan):
        row = dict(item, outcome='invalid', usable=False, paired=False, reason='')
        trials.append(row)
        try:
            data = read_trial(root, output, row, gap, allow_csv)
            if data:
                samples[i] = data
                identities[(row['goal_id'], data[0][1])].append(i)
        except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError, OverflowError) as exc:
            row['reason'] = f'{type(exc).__name__}: {exc}'
    for indices in identities.values():
        if len(indices) > 1:
            for i in indices:
                trials[i]['reason'] = 'duplicate goal id and first source timestamp'
                del samples[i]
    blocks = defaultdict(list)
    metrics = []
    for i in sorted(samples):
        row = trials[i]
        row['usable'] = True
        blocks[(row['pair_id'], row['repeat'])].append(i)
        errors[i] = joint_errors(samples[i])
        for joint, values in errors[i].items():
            metrics.append(dict(plan[i], joint=joint, **describe(values)))
    for indices in blocks.values():
        if len(indices) == 2:
            for i in indices:
                trials[i]['paired'] = True
    write_table(output / 'trials.csv', TRIAL, trials)
    write_table(output / 'per_run.csv', PLAN + ('joint',) + METRICS, metrics)
    summary = list(summarize(trials, errors))
    write_table(output / 'table8.csv', ('cohort', 'method', 'joint', 'runs', 'pairs',
                'run_rmse_mean_rad', 'run_rmse_sd_rad') + METRICS, summary)
    planned = {(r['pair_id'], r['method'], r['run_id']) for r in plan}
    extras = sorted(p.relative_to(root).as_posix() for p in root.glob('*/*/executions/*') if p.is_dir()
                    and (p.parents[2].name, p.parents[1].name, p.name) not in planned)
    report = dict(schedule_sha256=digest(schedule), max_gap_s=gap, allow_csv=allow_csv,
                  unscheduled_directories=extras, methods={})
    for method in METHODS:
        rows = [r for r in trials if r['method'] == method]
        report['methods'][method] = dict(planned=len(rows), outcomes=dict(Counter(r['outcome'] for r in rows)),
                                        usable=sum(r['usable'] for r in rows),
                                        paired=sum(r['paired'] for r in rows))
    # Select by schedule order only. Do not pick a visually favourable trajectory.
    example = next((ids for ids in blocks.values() if len(ids) == 2), [])
    if example:
        report['example'] = [plan[i] for i in example]
        with (output / 'example_errors.csv').open('x', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow((*PLAN, *FIELDS, *(j+'_error_rad' for j in JOINTS)))
            for i in example:
                for k, sample in enumerate(samples[i]):
                    writer.writerow((*(plan[i][x] for x in PLAN), *sample, *(errors[i][j][k] for j in JOINTS)))
    save_json(output / 'audit.json', report)
    if figures and metrics:
        from .replay_plots import draw
        draw(output, metrics, {trials[i]['method']: (samples[i], errors[i]) for i in example})
    return report
