"""Read paired detection batches and render figures without a ROS master or a camera."""
import csv
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from .detection_experiment import MODELS
from .plot_style import ALGORITHM_COLORS, DATA_LINE, IMAGE_FORMATS, REFERENCE_LINE, count_shades
from .run_directory import export_run

LABELS = {'bottle': '瓶', 'can': '罐', 'box': '盒'}
RAW = {'counts': '各类预测框数量分布', 'series': '逐帧预测框数量', 'latency': '逐帧预测耗时'}
EVALUATED = {'matched': '每帧匹配件数分布', 'objects': '逐件匹配率', 'errors': '漏检与多检联合分布'}
COUNT_FILE = 'reference_counts.json'


def _validate_targets(counts):
    if len(counts) != len(LABELS) or any(type(n) is not int or not 0 <= n <= 99999 for n in counts):
        raise ValueError('请分别填写每帧应有的瓶、罐、盒数量，允许为 0。')


def save_targets(folder, counts):
    """Store only the fixed per-class counts, independently of predictions."""
    _validate_targets(counts)
    with TemporaryDirectory(dir=folder, prefix='.ref-') as tmp:
        path = Path(tmp) / COUNT_FILE
        path.write_text(json.dumps(dict(zip(LABELS, counts)), indent=2) + '\n', encoding='utf-8')
        path.replace(folder / COUNT_FILE)


def _read_targets(folder):
    path = folder / COUNT_FILE
    if path.is_file():
        doc = json.loads(path.read_text(encoding='utf-8-sig'))
        if not isinstance(doc, dict) or set(doc) != set(LABELS):
            raise ValueError('reference_counts.json 应包含 bottle、can、box 三项')
        counts = [doc[key] for key in LABELS]
        _validate_targets(counts)
        return counts


def batches(path):
    """A batch root, a file in a batch, or a parent containing several runs."""
    path = Path(path).expanduser().resolve()
    if path.is_file():
        path = path.parent
    if not path.is_dir():
        raise ValueError('请选择已有的视觉实验目录或 CSV 文件')
    if (path / 'frames.csv').is_file():
        return [path]
    found = []
    for folder, children, files in os.walk(path):
        if 'frames.csv' in files:
            found.append(Path(folder))
            children.clear()
        else:
            children[:] = [s for s in children if not s.startswith('.') and s not in ('captures', 'samples')]
    if not found:
        raise ValueError('未找到 frames.csv。请选择定帧、视频或逐件评估目录')
    return sorted(found, key=lambda f: (f / 'frames.csv').stat().st_mtime_ns, reverse=True)


def _rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def read_batch(folder):
    folder = Path(folder)
    meta_path = folder / 'summary.json'
    meta = json.loads(meta_path.read_text(encoding='utf-8-sig')) if meta_path.is_file() else {}
    raw = _rows(folder / 'frames.csv')
    if not raw:
        raise ValueError('frames.csv 没有数据')
    # A standalone evaluation has its own frames.csv with per-object indicators.
    standalone = 'matched' in raw[0]
    evaluation = folder if standalone else folder / 'evaluation'
    if not {'frame', 'model', *LABELS, 'ms' if standalone else 'predict_ms'} <= raw[0].keys():
        raise ValueError('frames.csv 缺少帧号、模型、分类计数或预测耗时')
    if (standalone or (evaluation / 'frames.csv').is_file()) and not (evaluation / 'reference.csv').is_file():
        raise ValueError('逐件评估需要同目录下的 reference.csv')
    references = []
    annotated = {}
    if standalone or (evaluation / 'frames.csv').is_file():
        references = _rows(evaluation / 'reference.csv')
        ids = [r['id'] for r in references]
        if not ids or not all(ids) or len(set(ids)) != len(ids) or any(r['class_name'] not in LABELS for r in references):
            raise ValueError('参考物体编号重复、为空或类别无效')
        for row in raw if standalone else _rows(evaluation / 'frames.csv'):
            key = (float(row['threshold']), row['model'], int(row['frame']))
            if key in annotated:
                raise ValueError('匹配记录重复')
            annotated[key] = row
    default = meta.get('display_confidence')
    by_key = {}
    for row in raw:
        threshold = row.get('threshold', default)
        # An isolated video frames.csv does not identify its display threshold.
        t = float(threshold) if threshold is not None else None
        if t is not None and not 0 <= t <= 1:
            raise ValueError('置信度阈值超出范围')
        key = t, row['model'], int(row['frame'])
        if key in by_key or row['model'] not in MODELS:
            raise ValueError('帧记录重复或模型名称无效')
        by_key[key] = row
    if references and annotated.keys() != by_key.keys():
        raise ValueError('逐件评估与原始批次的模型、帧号或阈值不一致')
    manual_targets = None if references else _read_targets(folder)
    thresholds = sorted({key[0] for key in by_key}, reverse=True)
    n = int(meta.get('frames', len({key[2] for key in by_key})))
    if n < 1 or len(by_key) != n * len(MODELS) * len(thresholds):
        raise ValueError('帧数不足或两模型记录不完整')
    result = {}
    for t in thresholds:
        def get_rows(source):
            try:
                return [[source[t, m, i] for i in range(n)] for m in MODELS]
            except KeyError as exc:
                raise ValueError('帧号不连续或缺少对应模型记录') from exc

        rows = get_rows(by_key)
        def column(field, dtype=float, source=rows):
            return np.array([[r[field] for r in group] for group in source], dtype=dtype)

        if 'stamp_ns' in raw[0]:
            stamps = column('stamp_ns', np.int64)
            if not np.array_equal(stamps[0], stamps[1]):
                raise ValueError('两模型的源时间戳不匹配')
        counts = np.stack([column(c, int) for c in LABELS], axis=2)
        times = column('ms' if standalone else 'predict_ms')
        if np.any(counts < 0) or not np.isfinite(times).all() or np.any(times < 0):
            raise ValueError('框数或耗时无效')
        if 'count' in raw[0] and not np.array_equal(counts.sum(axis=2), column('count', int)):
            raise ValueError('逐帧总框数与三类数量之和不一致')
        data = dict(n=n, threshold=t, counts=counts, times=times, references=references,
                    charts=dict(EVALUATED if references else {}, **RAW))
        if {'capture_s', 'warmup_s', 'prediction_wall_s', 'total_s'} <= meta.keys():
            other = meta['total_s'] - meta['capture_s'] - meta['warmup_s'] - meta['prediction_wall_s']
            data['timing'] = ('采集或解码 {capture_s:.2f} s    预热 {warmup_s:.2f} s    '
                              '预测含通信 {prediction_wall_s:.2f} s    其他 {other:.2f} s    '
                              '合计 {total_s:.2f} s').format(other=other, **meta)
        if 'mean_confidence' in raw[0]:
            confidence = np.array([[float(r['mean_confidence']) if r['mean_confidence'] else np.nan
                                    for r in group] for group in rows])
            if np.any((counts.sum(axis=2) > 0) & ~((confidence >= 0) & (confidence <= 1))):
                raise ValueError('有预测框的帧缺少有效置信度')
            data['confidence'] = confidence
            data['charts']['confidence'] = '逐帧平均置信度'
        if references:
            labels = get_rows(annotated)
            if any(not np.array_equal(column(c, int, labels), counts[:, :, j])
                   for j, c in enumerate(LABELS)) or not np.allclose(column('ms', float, labels), times):
                raise ValueError('逐件评估与本批预测数量或耗时不一致')
            hits = np.stack([column(r['id'], int, labels) for r in references], axis=2)
            matched = np.stack([hits[:, :, [r['class_name'] == c for r in references]].sum(axis=2)
                                for c in LABELS], axis=2)
            extra = (counts - matched).sum(axis=2)
            if (not np.isin(hits, [0, 1]).all() or (matched > counts).any()
                    or not np.array_equal(hits.sum(axis=2), column('matched', int, labels))
                    or not np.array_equal(extra, column('extras', int, labels))):
                raise ValueError('逐件匹配标志与汇总计数不一致')
            targets = [sum(r['class_name'] == c for r in references) for c in LABELS]
            data.update(hits=hits, matched=matched, extra=extra, targets=targets)
        elif manual_targets is not None:
            data['targets'] = manual_targets
        result[t] = data
    return result


def save_batch(source, parent):
    """Publish a completed temporary run under a new name without partial copies."""
    if not all((source / name).is_file() for name in ('frames.csv', 'models.csv', 'detections.csv', 'summary.json')):
        raise ValueError('批次文件不完整')
    return export_run(source, parent, 'detection')


def reference_label(data):
    if 'targets' not in data:
        return '未提供参考数量'
    source = '逐件参考' if data['references'] else '手动参考'
    return source + '    ' + '    '.join(f'{cls} {n} 件' for cls, n in zip(LABELS.values(), data['targets']))


def accuracy(data):
    """Keep counting agreement separate from one-to-one object matches."""
    same_count = data['counts'] == data['targets']
    result = {'数量相符': same_count}
    if data['references']:
        complete = data['matched'] == data['targets']
        result.update({'全部匹配': complete, '该类全对': complete & same_count})
    return result


def _distribution(fig, data, matched):
    from matplotlib.legend_handler import HandlerTuple
    from matplotlib.transforms import blended_transform_factory
    from matplotlib.patches import Patch, Rectangle

    values = data['matched' if matched else 'counts']
    stats = accuracy(data) if 'targets' in data else {}
    columns = [key for key in ('全部匹配' if matched else '数量相符', '该类全对') if key in stats]
    peak = int(values.max())
    limit = max(3, min(6, peak))
    palettes = {method: count_shades(method) for method in MODELS}
    left_margin = .276 if stats else .222
    ax = fig.add_axes([left_margin, .211, .958 - left_margin - .128*len(columns), .553])
    transform = blended_transform_factory(fig.transFigure, ax.transData)
    if stats:
        source = '逐件参考' if data['references'] else '手动参考'
        fig.text(.05, .864, f"{source}    每帧共 {sum(data['targets'])} 件", fontsize=9, color='#183953')
        fig.text(.067, .79, '应有数量', ha='center', fontsize=8.6, color='#183953')
        for i, (cls, expected) in enumerate(zip(LABELS.values(), data['targets'])):
            ax.text(.067, i*2+.5, f'{cls}\n{expected} 件', ha='center', va='center',
                    fontsize=10, color='#183953', transform=transform, linespacing=1.4)
    else:
        fig.text(.05, .864, reference_label(data), fontsize=9, color='#183953')
    for k, column in enumerate(columns):
        x = ax.get_position().x1 + .082 + k*.128
        fig.text(x, .79, column, ha='center', fontsize=8.6, color='#183953')
        for row, total in enumerate(stats[column].sum(axis=1).T.ravel()):
            ax.text(x, row-.145, f"{total/data['n']:.1%}", ha='center', va='center',
                    fontsize=9.2, color='#183953', transform=transform)
            ax.text(x, row+.19, f"{total}/{data['n']}", ha='center', va='center',
                    fontsize=7.6, color='#52677B', transform=transform)
    labels = []
    for i, cls in enumerate(LABELS.values()):
        for j, (method, model) in enumerate(MODELS.items()):
            labels.append(model if stats else f'{cls}   {model}')
            freq = np.bincount(np.minimum(values[j, :, i], limit), minlength=limit+1)
            left = 0
            for k, number in enumerate(freq):
                width = 100 * number / data['n']
                pooled = k == limit and peak > limit
                ax.barh(i*2+j, width, left=left, height=.67, color=palettes[method][k])
                if stats and number and not pooled and k == data['targets'][i]:
                    # Two contrasting strokes keep the highlight visible on every fill.
                    for color, weight in (('#132D40', 2.3), ('white', .85)):
                        ax.add_patch(Rectangle((left, i*2+j-.335), width, .67, fill=False,
                                               ec=color, lw=weight, zorder=4, clip_on=False))
                if width >= max(8, 2.7 * len(str(number))):
                    ax.text(left+width/2, i*2+j, str(number), ha='center', va='center',
                            color='white' if k >= 3 else '#10263B', fontsize=9)
                left += width
    ax.set_yticks(range(6))
    ax.set_yticklabels(labels)
    for tick, method in zip(ax.get_yticklabels(), list(MODELS) * len(LABELS)):
        tick.set_color(ALGORITHM_COLORS[method])
    ax.set(ylim=(5.55,-.55), xlim=(0,100), xlabel='帧占比（%）')
    for y in (1.5, 3.5):
        ax.axhline(y, color='#ADBBC6', lw=.5)
    handles = [tuple(Patch(facecolor=palettes[m][k]) for m in MODELS) for k in range(limit+1)]
    counts = [('≥' if k == limit and peak > limit else '') + str(k) for k in range(limit+1)]
    ax.legend(handles, counts, handler_map={tuple: HandlerTuple(ndivide=None, pad=0)},
              ncol=limit+1, loc='lower center', bbox_to_anchor=(.5,1.01), borderaxespad=0,
              columnspacing=.75, handlelength=1.2, handletextpad=.35, fontsize=8.6)
    note = '深浅表示每帧' + ('匹配件数' if matched else '预测框数') + '，数字为帧数。'
    if stats:
        note += '描边标出与应有数量相符的色块。' if peak <= limit else '合并区间不描边，右侧按原始数值统计。'
    if data['references']:
        note += '该类全对要求全部匹配且无多余框。'
        exact = stats['该类全对'].all(axis=2).sum(axis=1)
        note += '\n整帧全对    ' + '       '.join(f'{m}  {v}/{data["n"]} 帧' for m,v in zip(MODELS.values(),exact))
    elif stats:
        note += '数量相符仅比较框数与参考件数。'
    fig.text(.05, .032, note, fontsize=8.4, color='#384F66', linespacing=1.5)


def _errors(fig, data):
    from matplotlib.colors import LinearSegmentedColormap
    missed = len(data['references']) - data['hits'].sum(axis=2)
    extra = data['extra']
    nx, ny = [min(9, max(3, int(arr.max())+1)) for arr in (extra, missed)]
    fig.subplots_adjust(left=.10, right=.965, bottom=.18, top=.80, wspace=.31)
    for j, (ax, method) in enumerate(zip(fig.subplots(1, 2), MODELS)):
        color = ALGORITHM_COLORS[method]
        cmap = LinearSegmentedColormap.from_list(method, ['#FFFFFF', color])
        table = np.zeros((ny, nx), dtype=int)
        np.add.at(table, (np.minimum(missed[j],ny-1),np.minimum(extra[j],nx-1)), 1)
        ax.imshow(table, vmin=0, vmax=data['n'], cmap=cmap, aspect='auto')
        for y, x in np.ndindex(table.shape):
            val = table[y, x]
            ax.text(x, y, str(val), color='white' if val > data['n']*.75 else '#10263B',
                    ha='center', va='center', fontsize=8.5)
        ax.set_title(f"{MODELS[method]}    整帧全对 {table[0,0]}/{data['n']}", color=color)
        ax.set(xlabel='多检框数（FP）', ylabel='漏检件数（FN）')
        for axis, size, peak in [(ax.xaxis, nx, extra.max()), (ax.yaxis, ny, missed.max())]:
            axis.set_ticks(range(size))
            axis.set_ticklabels([('≥' if v == size-1 and peak >= size else '') + str(v)
                                 for v in range(size)])
    fig.text(.05, .035, reference_label(data) + '。左上角为全部匹配且无多余框的帧数。', fontsize=8.5)


def _curves(fig, data, kind):
    from matplotlib.ticker import MaxNLocator
    many = kind == 'series'
    axes = fig.subplots(3 if many else 1, 1, squeeze=False, sharex=True).ravel()
    fig.subplots_adjust(left=.13, right=.956, bottom=.19 if kind == 'latency' else .15, top=.817, hspace=.28)
    n = data['n']
    for k, ax in enumerate(axes):
        for j, (method, model) in enumerate(MODELS.items()):
            if many:
                y = data['counts'][j,:,k]
                ax.set_ylabel(list(LABELS.values())[k]+'（框）')
                ax.yaxis.set_major_locator(MaxNLocator(nbins=4, integer=True))
            elif kind == 'confidence':
                y = data['confidence'][j]
                ax.set_ylabel('平均置信度')
                ax.set_ylim(0,1.02)
            else:
                y = data['times'][j]
                ax.set_ylabel('预测耗时（ms）')
                model += f'   均值 {y.mean():.2f}    P95 {np.percentile(y,95):.2f} ms'
            # Stagger markers on equal counts without offsetting the observations.
            step = max(2, n // 12)
            ax.plot(np.arange(n), y, lw=1, color=ALGORITHM_COLORS[method], ls=DATA_LINE,
                    marker=({'gc_yolo': 's', 'yolo11n': 'o'}[method] if many else '.' if n < 20 else None),
                    markevery=(j * (step // 2), step) if many and n >= 20 else None,
                    markersize=3.3, label=model)
        if many:
            peak = max(1, data['counts'][:,:,k].max())
            if 'targets' in data:
                expected = data['targets'][k]
                peak = max(peak, expected)
                ax.axhline(expected, color='#00745A', lw=2.4, ls=REFERENCE_LINE,
                           zorder=1.9, label='参考数量')
                ax.set_ylabel(f'{list(LABELS.values())[k]}（框）\n参考 {expected} 件')
            ax.set_ylim(-.2, peak+.35)
        ax.grid(axis='y')
        ax.xaxis.set_major_locator(MaxNLocator(nbins=8, integer=True))
    axes[-1].set_xlabel('帧序号')
    if kind == 'latency':
        fig.text(.05, .036, data.get('timing', '单模型耗时包含预处理、网络推理与后处理。'), fontsize=8.3)
    fig.legend(*axes[0].get_legend_handles_labels(), ncol=3 if many else 2, loc='upper center',
               bbox_to_anchor=(.5,.918))


def render(data, kind, stream, fmt='png', dpi=180):
    if fmt not in IMAGE_FORMATS.values():
        raise ValueError('请选择 PNG 或 PDF 格式。')
    import matplotlib as mpl
    from matplotlib import font_manager
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    names = {f.name for f in font_manager.fontManager.ttflist}
    family = next((f for f in ['SimSun','Noto Serif CJK SC','Noto Serif CJK JP',
                               'Noto Sans CJK JP','Droid Sans Fallback'] if f in names), None)
    if not family:
        raise ValueError('请先安装中文字体，例如 Noto Serif CJK')
    with mpl.rc_context({'font.family': family, 'font.size': 9, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.linewidth': .6, 'legend.frameon': False,
                         'axes.unicode_minus': False, 'grid.color': '#DCE4EA', 'grid.linewidth': .5}):
        fig = Figure(figsize=(7.1, 4.6))
        FigureCanvasAgg(fig)
        title = data['charts'][kind]
        t = data['threshold']
        label = f'置信度 ≥ {t:.2f}' if t is not None else '阈值未记录'
        if kind == 'latency':
            label = '单模型 predict 调用'
        fig.text(.05,.938,title,fontsize=12,color='#183953')
        fig.text(.953,.938,f"{label}     每模型 {data['n']} 帧",ha='right',fontsize=9)
        if kind in ('counts','matched'):
            _distribution(fig, data, kind == 'matched')
        elif kind == 'errors':
            _errors(fig, data)
        elif kind == 'objects':
            ax = fig.add_axes([.108,.18,.85,.62])
            x = np.arange(len(data['references']))
            for j, (method, model) in enumerate(MODELS.items()):
                positions = x+(j-.5)*.42
                totals = data['hits'][j].sum(axis=0)
                rates = 100 * totals / data['n']
                ax.bar(positions, rates, width=.40, color=ALGORITHM_COLORS[method], label=model)
                if len(x) <= 12:
                    for pos, rate, total in zip(positions, rates, totals):
                        ax.text(pos, rate+1.5, str(total), ha='center', va='bottom',
                                rotation=90 if len(str(data['n'])) > 3 else 0, fontsize=7.3)
            ax.set_xticks(x)
            ax.set_xticklabels([r['id'] for r in data['references']], rotation=45 if len(x)>12 else 0)
            ax.set(ylim=(0,118),ylabel='匹配帧占比（%）',xlabel='物体编号')
            note = '    柱顶数字为匹配帧数。' if len(x) <= 12 else ''
            fig.text(.05,.035,reference_label(data) + note,fontsize=8.5)
            ax.legend(loc='lower center',bbox_to_anchor=(.5,1),ncol=2)
            ax.grid(axis='y')
            ax.set_axisbelow(True)
        else:
            _curves(fig, data, kind)
        if fmt == 'pdf':
            # Noetic's Matplotlib PDF backend cannot subset Noto CJK collections.
            from matplotlib.backends.backend_cairo import FigureCanvasCairo
            FigureCanvasCairo(fig).print_pdf(str(stream) if isinstance(stream, Path) else stream)
        else:
            fig.savefig(stream, format=fmt, dpi=dpi)
        fig.clear()
