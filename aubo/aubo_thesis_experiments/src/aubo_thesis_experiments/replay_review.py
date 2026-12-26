"""Table 8 reference, independent recalculation and immutable review snapshots."""
import csv
import json
import math
from datetime import datetime, timezone
from uuid import uuid4

from .paired_joints import JOINTS, METHODS, read_json, save_json
from .replay import (PLAN, analyze, digest, load_schedule, make_schedule, read_samples,
                     recover_feedback, write_table)

# Submitted JCD Table 8. Last row aggregates all six joints, not a seventh axis.
ORIGINAL = {
    'nsg': ((.0228, .0322), (.0148, .0210), (.0165, .0233), (.0293, .0415),
            (.0200, .0283), (.0155, .0219), (.0205, .0415)),
    'rrt_connect': ((.0080, .0113), (.0228, .0322), (.0149, .0211), (.0297, .0420),
                    (.0192, .0272), (.0164, .0232), (.0197, .0420)),
}
COHORTS = ('all_usable', 'paired')
SOURCES = {'new': '独立补测', 'historical': '历史记录复算', 'pilot': '调试或未核实'}
FORMULAS = """原表核对（候选解释，未经原程序或工作表证实）
按原表每轴显示的最大绝对误差计算 MaxAE / √2，再四舍五入至 4 位。该关系适用于理想正弦波的完整周期。
只检验数值是否吻合，不据此推断历史计算过程。汇总行不作此换算。

逐样本复算（rad）
e = actual − desired。每个关节汇集入选试次的同步样本。RMSE = √(Σe² / N)，MaxAE = max |e|。
六轴合计按所有标量样本汇集。每次 RMSE 的等权平均另列于 table8.csv。差值 = 复算值 − 原表显示值。
不同批次的差值不能用于推断原计算偏差。缺失或不合格记录留空。"""
COLUMNS = ('source', 'cohort', 'method', 'joint', 'old_rmse', 'old_max', 'candidate_max_div_sqrt2',
           'candidate_match_4dp', 'runs', 'samples', 'new_rmse', 'new_max', 'delta_rmse', 'delta_max')


def unique_name(prefix):
    return prefix + '-' + datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + uuid4().hex[:8]


def rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def compare(summary, source, cohort):
    if source not in SOURCES or cohort not in COHORTS:
        raise ValueError('未知记录类型或统计口径')
    stats = {(r['method'], r['joint']): r for r in summary if r['cohort'] == cohort}
    result = []
    for method in METHODS:
        for joint, (old, peak) in zip((*JOINTS, 'all_joints'), ORIGINAL[method]):
            guess = peak / math.sqrt(2) if joint in JOINTS else None
            r = stats.get((method, joint))
            rms = float(r['rmse_rad']) if r else None
            maximum = float(r['max_abs_rad']) if r else None
            result.append(dict(zip(COLUMNS, (
                source, cohort, method, joint, old, peak, guess,
                round(guess, 4) == old if guess is not None else None,
                r['runs'] if r else 0, r['samples'] if r else 0, rms, maximum,
                rms-old if r else None, maximum-peak if r else None))))
    return result


def run_folder(root, item):
    return root / item['pair_id'] / item['method'] / 'executions' / item['run_id']


def schedule_for(root):
    plan = load_schedule(root / 'schedule.csv')
    for row in plan:
        path = run_folder(root, row)
        if root.resolve() not in path.resolve().parents or any(
                folder.is_symlink() for folder in (path, path.parent, path.parents[1], path.parents[2])):
            raise ValueError('试次目录不能使用链接或离开批次目录')
    return plan


def create_batch(root, easy, hard, repeats, seed):
    plan = list(make_schedule(easy, hard, repeats, seed))
    root.mkdir(parents=True, exist_ok=False)
    write_table(root / 'schedule.csv', PLAN, plan)
    save_json(root / 'design.json', dict(easy=easy, hard=hard, repeats=repeats, seed=seed,
                                        schedule_sha256=digest(root / 'schedule.csv')))


def append_note(root, item, text):
    if not text.strip():
        raise ValueError('请填写证据位置或实际观察')
    entry = dict(at=datetime.now(timezone.utc).isoformat(), trial=item, note=text.strip())
    with (root / 'review_notes.jsonl').open('a', encoding='utf-8') as f:
        f.write(json.dumps(entry, ensure_ascii=False) + '\n')


def notes(root):
    file = root / 'review_notes.jsonl'
    if not file.exists():
        return []
    with file.open(encoding='utf-8') as f:
        return [json.loads(line) for line in f if line.strip()]


def trial_state(root, item):
    folder = run_folder(root, item)
    path = folder / 'execution_status.json'
    if not path.exists():
        return ('记录不全' if folder.exists() else '待执行'), ''
    try:
        status = read_json(path)
        if type(status['success']) is not bool:
            raise ValueError('执行结果格式异常')
        outcome = '执行流程成功' if status['success'] else '执行流程失败'
        details = [str(status.get('error') or '')]
        if 'stage' in status:
            details.append('流程阶段 ' + status['stage'])
        return outcome, '  ·  '.join(filter(None, details))
    except (OSError, ValueError, KeyError, TypeError) as exc:
        return '状态异常', str(exc)


def rebuild(root, source, allow_csv=False):
    plan = schedule_for(root)
    output = root / '_reports' / unique_name('audit')
    report = analyze(root, root / 'schedule.csv', output, allow_csv=allow_csv)
    summary = rows(output / 'table8.csv')
    comparison = [line for cohort in COHORTS for line in compare(summary, source, cohort)]
    write_table(output / 'table8_comparison.csv', COLUMNS, comparison)
    ledger = notes(root)
    save_json(output / 'notes.json', ledger)
    explanation = [SOURCES[source], FORMULAS, '', '原始计算方式的证据与核查说明']
    explanation += [n['at'] + '  ' + n['note'] for n in ledger if n['trial'] is None] or ['待查证']
    (output / 'formulas.txt').write_text('\n'.join(explanation) + '\n', encoding='utf-8')
    trials = rows(output / 'trials.csv')
    failures = []
    for item, trial in zip(plan, trials):
        if trial['usable'] == 'True':
            continue
        failure = dict(trial)
        failure['observations'] = '\n'.join(n['note'] for n in ledger if n['trial'] == item)
        failures.append(failure)
    write_table(output / 'exceptions.csv', (*trials[0], 'observations'), failures)
    save_json(output / 'review.json', dict(source=source, source_label=SOURCES[source],
                                           schedule_sha256=report['schedule_sha256']))
    render_outcomes(trials, output)
    return output


def render_outcomes(trials, output):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=(8.5, 4), tight_layout=True)
    FigureCanvasAgg(fig)
    ax = fig.subplots()
    groups = ('usable', 'excluded', 'failed', 'missing', 'incomplete', 'invalid')
    for method, shift, color in zip(METHODS, (-.19, .19), ('#14698C', '#C95624')):
        items = [('usable' if t['usable']=='True' else 'excluded') if t['outcome']=='success'
                 else t['outcome'] for t in trials if t['method']==method]
        totals = [items.count(g) for g in groups]
        x = [i+shift for i in range(len(groups))]
        ax.bar(x, totals, width=.36, label='NSG-RRT-Connect' if method=='nsg' else 'RRT-Connect', color=color)
        for pos, n in zip(x, totals):
            ax.text(pos, n, str(n), va='bottom', ha='center', fontsize=9)
    ax.set_ylim(0, max(1, ax.get_ylim()[1]*1.22))
    ax.set_xticks(range(len(groups)))
    ax.set_xticklabels(['Usable', 'Excluded', 'Run failed', 'Missing', 'Incomplete', 'Invalid'])
    ax.set_ylabel('Scheduled trials')
    ax.legend(loc='upper center', ncol=2, frameon=False)
    for suffix in ('png', 'pdf'):
        fig.savefig(output / ('outcomes.'+suffix), dpi=200)


def trace_file(root, item):
    """Independent review is allowed for incomplete trials and cannot promote them."""
    folder = run_folder(root, item)
    saved = folder / 'feedback.csv'
    if not (folder / 'controller.jsonl').is_file():
        return saved, '仅有反馈 CSV，未核对控制器原始日志'
    target = root / '_reports' / unique_name('trace')
    recover_feedback(folder, target)
    file = target / 'feedback.csv'
    if saved.exists() and read_samples(saved) != read_samples(file):
        raise ValueError('重建反馈与已有 CSV 不符。请核对 ' + str(target))
    return file, '已按目标 ID 与下发轨迹重建，单次查看不判断是否入表'


def render_trace(path, output, title, residual):
    """Produce a six-axis plot from the same desired and actual samples."""
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    data = read_samples(path)
    figure = Figure(figsize=(10, 5.8), tight_layout=True)
    FigureCanvasAgg(figure)
    axes = figure.subplots(3, 2, sharex=True)
    figure.suptitle(title, fontsize=11, color='#263e55')
    groups = []
    for point in data:
        if not groups or point[0] - groups[-1][-1][0] > .25 + 1e-9:
            groups.append([])
        groups[-1].append(point)
    for i, ax in enumerate(axes.flat):
        for part in groups:
            t = [v[0] for v in part]
            q = [v[2+i] for v in part]
            a = [v[8+i] for v in part]
            mark = '.' if len(part) == 1 else None
            if residual:
                ax.plot(t, [x-y for x, y in zip(a, q)], color='#126e76', lw=1.2, marker=mark)
            else:
                ax.plot(t, q, color='#244e8a', lw=1.4, label='Desired', marker=mark)
                ax.plot(t, a, '--', color='#bd5029', lw=1.1, label='Actual', marker=mark)
        if i == 0 and not residual:
            handles, labels = ax.get_legend_handles_labels()
            ax.legend(handles[:2], labels[:2], fontsize=8, ncol=2, frameon=False)
        if residual:
            ax.axhline(0, color='#66798e', lw=.65)
        ax.set_title('J%d   %s' % (i+1, JOINTS[i].replace('_joint', '')), loc='left', fontsize=10)
        ax.set_ylabel('Error (rad)' if residual else 'Angle (rad)', fontsize=9)
        ax.tick_params(labelsize=8)
        ax.grid(lw=.5, color='#dce5ea')
        if i >= 4:
            ax.set_xlabel('Time (s)', fontsize=9)
    output.mkdir(parents=True, exist_ok=False)
    save_json(output / 'source.json', {'path': str(path), 'sha256': digest(path), 'title': title})
    for suffix in ('png', 'pdf'):
        figure.savefig(output / ('trace.' + suffix), dpi=180)
    return output / 'trace.png'
