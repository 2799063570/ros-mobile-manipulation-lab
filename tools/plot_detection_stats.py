#!/usr/bin/env python3
"""Plot a fixed-frame experiment. Requires Python 3, Matplotlib >=3.6, NumPy, pandas."""
import argparse
import json
from pathlib import Path
import shutil
import tempfile

import matplotlib as mpl
mpl.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np
import pandas as pd

MODELS = {"yolo11n": "YOLO11n-OBB", "gc_yolo": "GC-YOLO"}
CLASSES = {"bottle": "瓶", "can": "罐", "box": "盒"}
THRESHOLDS = (.25, .60)
NAVY, RED, TEAL, INK, GREY = "#205C91", "#C14A24", "#007962", "#192737", "#536779"
COLORS = (NAVY, RED)
MM = 1 / 25.4


def configure(directory):
    # Matplotlib sees only the first face of a TTC. Extract the Simplified Chinese face.
    family = "Noto Serif CJK SC"
    collection = Path("/usr/share/fonts/opentype/noto/NotoSerifCJK-Regular.ttc")
    if collection.exists():
        from fontTools.ttLib import TTFont
        font = TTFont(collection, fontNumber=2)
        local = Path(directory) / "Song.otf"
        font.save(local)
        font.close()
        fm.fontManager.addfont(str(local))
    names = {f.name for f in fm.fontManager.ttflist}
    chinese = next((f for f in [family, "SimSun", "Songti SC", "Source Han Serif SC",
                                "Noto Serif CJK JP", "Noto Sans CJK JP"] if f in names), None)
    if not chinese:
        raise ValueError("请安装宋体或 Noto Serif CJK 中文字体")
    latin = next((f for f in ["Times New Roman", "Liberation Serif", "STIXGeneral"] if f in names))
    mpl.rcParams.update({
        "font.family": [latin, chinese], "font.size": 9.4, "text.color": INK,
        "axes.labelcolor": INK, "axes.edgecolor": GREY, "axes.linewidth": .65,
        "axes.spines.right": False, "axes.spines.top": False, "axes.axisbelow": True,
        "axes.titlesize": 10, "axes.labelsize": 9.4, "xtick.color": INK, "ytick.color": INK,
        "xtick.major.size": 3, "ytick.major.size": 3, "xtick.major.width": .6,
        "ytick.major.width": .6, "grid.linewidth": .45, "grid.color": "#D8E0E7",
        "legend.frameon": False, "legend.fontsize": 9, "legend.handlelength": 2,
        "pdf.fonttype": 3, "svg.fonttype": "none", "savefig.facecolor": "white",
        "axes.unicode_minus": False, "mathtext.fontset": "stix",
    })


def read_batch(root):
    meta = json.loads((root / "summary.json").read_text(encoding="utf-8"))
    n = meta["frames"]
    if meta.get("render") is not False or n < 2 or meta["settings"]["confidence"] > .25:
        raise ValueError("需要至少两帧且保存置信度下限不超过 0.25 的定帧统计批次")
    f = pd.read_csv(root / "frames.csv")
    d = pd.read_csv(root / "detections.csv")
    if not d.class_name.isin(CLASSES).all() or not d.confidence.between(0, 1).all():
        raise ValueError("类别或置信度异常")
    if not d.model.isin(MODELS).all() or not d.frame.isin(range(n)).all():
        raise ValueError("预测与批次模型或帧号不符")
    if len(f) != 4*n or f.groupby("frame").stamp_ns.nunique().ne(1).any():
        raise ValueError("同一帧的模型记录未对齐")
    # Highest and second-highest scores suffice for all presence and multiplicity counts.
    scores = np.zeros((2, 3, n, 2))
    latency = np.empty((2, n))
    for mi, model in enumerate(MODELS):
        for ci, cls in enumerate(CLASSES):
            subset = d[(d.model == model) & (d.class_name == cls)]
            for frame, series in subset.groupby("frame").confidence:
                top = np.sort(series.to_numpy())[::-1][:2]
                scores[mi, ci, frame, :len(top)] = top
        for t in THRESHOLDS:
            part = f[(f.model == model) & (f.threshold == t)].sort_values("frame")
            if not np.array_equal(part.frame, np.arange(n)):
                raise ValueError("缺帧或重复帧")
            if not np.array_equal(np.minimum(part[list(CLASSES)].to_numpy(), 2),
                                  (scores[mi] >= t).sum(axis=-1).T):
                raise ValueError("逐框预测与逐帧统计不一致")
            if t == .25:
                latency[mi] = part.predict_ms
            elif not np.array_equal(latency[mi], part.predict_ms):
                raise ValueError("两档阈值应来自同一次预测")
    if not (np.isfinite(latency) & (latency > 0)).all():
        raise ValueError("耗时数据无效")
    return meta, scores, latency, f, d


def counts(scores, t):
    hits = scores[..., 0] >= t
    multi = (scores[..., 1] >= t).any(axis=1)
    return np.column_stack((hits.sum(axis=-1), (hits.all(axis=1) & ~multi).sum(axis=1),
                            multi.sum(axis=1)))


def panel(ax, letter, title):
    ax.set_title(f"({letter})  {title}", loc="left", pad=9)


def prevalence(fig, scores):
    n = scores.shape[2]
    axs = fig.subplots(1, 2, sharey=True)
    fig.subplots_adjust(left=.143, right=.975, top=.79, bottom=.17, wspace=.16)
    labels = ["瓶", "罐", "盒", "三类各一框", "同类多框"]
    y = np.array([4.4, 3.4, 2.4, 1., 0.])
    for ax, t, letter in zip(axs, THRESHOLDS, "ab"):
        panel(ax, letter, f"置信度阈值  {t:.2f}")
        ax.set(xlim=(0, 116), ylim=(-.57, 5), xlabel="帧占比（%）")
        ax.set_xticks(np.arange(0, 101, 20))
        ax.set_yticks(y, labels)
        ax.tick_params(axis="y", length=0, pad=7)
        ax.grid(axis="x")
        ax.axhline(1.7, color="#9FADB9", ls=(0, (3, 3)), lw=.55)
        for i, (v, color, name) in enumerate(zip(counts(scores, t), COLORS, MODELS.values())):
            bars = ax.barh(y + (.17 if i == 0 else -.17), v*100/n, .275, color=color,
                           label=name, linewidth=.45, edgecolor=color)
            for rect, k in zip(bars, v):
                label = f"{100*k/n:.1f}".removesuffix(".0")
                ax.text(rect.get_width()+1.6, rect.get_y()+rect.get_height()/2, label,
                        va="center", fontsize=8.2, color=color)
    fig.legend(*axs[0].get_legend_handles_labels(), loc="upper center", ncol=2,
               bbox_to_anchor=(.55, 1.017), columnspacing=2.8)
    return fig


def confidence(fig, scores):
    ax = fig.subplots()
    fig.subplots_adjust(left=.084, right=.871, top=.82, bottom=.17)
    ax.set(xlim=(-.012, 1), ylim=(-.6, 5.65), xlabel="每帧同类预测框的最高置信度")
    ax.set_xticks(np.arange(0, 1.01, .1))
    ax.set_yticks([4.5, 2.5, .5], CLASSES.values())
    ax.tick_params(axis="y", length=0, pad=7)
    ax.grid(axis="x")
    for y in [1.5, 3.5]:
        ax.axhline(y, color="#CBD5DE", lw=.55)
    for t in THRESHOLDS:
        ax.axvline(t, color=GREY, lw=.85, ls=(0, (4, 2)))
        ax.text(t, 5.72, f"{t:.2f}", ha="center", va="bottom", color=GREY, fontsize=8.7)
    ax.text(1.08, 5.72, "中位数", ha="center", va="bottom", color=GREY, fontsize=8.7)
    rng = np.random.default_rng(37)
    for i, color in enumerate(COLORS):
        for j in range(3):
            y = 4.5 - 2*j + (.39 if not i else -.39)
            x = scores[i, j, :, 0]
            x = x[x > 0]
            if len(x):
                q = np.percentile(x, [5, 25, 50, 75, 95])
                # Offsets are visual only, never applied to confidence values.
                ax.scatter(x, y+rng.uniform(-.23, .23, len(x)), s=3, alpha=.20,
                           facecolor=color, linewidth=0)
                ax.plot(q[[0, 4]], [y]*2, color=color, lw=1.1)
                ax.plot(q[[1, 3]], [y]*2, color=color, lw=3.5, solid_capstyle="butt")
                ax.plot(q[2], y, "o", mfc="white", mec=color, mew=1.05, ms=4)
            ax.text(1.08, y, f"{q[2]:.3f}" if len(x) else "—", color=color,
                    ha="center", va="center", fontsize=9)
    handles = [Line2D([], [], color=c, lw=2, marker="o", ms=4, mfc="white", label=name)
               for name, c in zip(MODELS.values(), COLORS)]
    fig.legend(handles=handles, ncol=2, loc="upper center", bbox_to_anchor=(.5, 1.01))
    return fig


def sensitivity(fig, grid, sweep, n):
    axs = fig.subplots(1, 2, sharey=True)
    fig.subplots_adjust(left=.104, right=.975, bottom=.19, top=.776, wspace=.115)
    for ax in axs:
        ax.grid(axis="y")
        ax.set(xlim=(grid.min(), grid.max()), ylim=(-3, 104), xlabel="置信度阈值")
        ax.set_xticks(np.arange(.2, .91, .1))
        ax.set_yticks(np.arange(0, 101, 20))
        for t in THRESHOLDS:
            ax.axvline(t, lw=.8, color="#8D98A1", ls=(0, (2, 2)))
    axs[0].set_ylabel("帧占比（%）")
    for ax, idx, names in zip(axs, [[0, 1, 2], [3, 4]],
                              [list(CLASSES.values()), ["三类各一框", "同类多框"]]):
        for k, (j, name) in enumerate(zip(idx, names)):
            ax.plot(grid, sweep[:, 1, j]*100/n, lw=1.55, label=name,
                    color=[TEAL, RED, NAVY][k], ls=["-", "--", "-."][k])
        ax.legend(loc="lower center", bbox_to_anchor=(.5, 1.005), ncol=len(names),
                  borderaxespad=0, handletextpad=.45, columnspacing=1.05)
    # Separate panel headings and legends to keep the data area clear.
    fig.text(.104, .94, "(a)  GC-YOLO 各类预测框出现频率", fontsize=10)
    fig.text(.563, .94, "(b)  GC-YOLO 框数分布", fontsize=10)
    return fig


def timing(fig, latency):
    n = latency.shape[1]
    ax, dist = fig.subplots(1, 2,
                                   gridspec_kw={"width_ratios": [1.55, 1]})
    fig.subplots_adjust(left=.089, right=.975, top=.795, bottom=.175, wspace=.31)
    panel(ax, "a", "逐帧预测耗时")
    panel(dist, "b", "经验累积分布")
    ax.set(xlabel="帧序号", ylabel="单帧耗时（ms）", xlim=(0, n+1))
    ax.xaxis.set_major_locator(MaxNLocator(nbins=6, integer=True))
    dist.set(xlabel="单帧耗时（ms）", ylabel="累积比例（%）", ylim=(-3, 104))
    dist.set_yticks(np.arange(0, 101, 20))
    for a in [ax, dist]:
        a.grid(axis="y")
    dist.axhline(95, color=GREY, lw=.7, ls=(0, (3, 3)))
    for i, (data, color, label) in enumerate(zip(latency, COLORS, MODELS.values())):
        ax.plot(np.arange(n), data, lw=.65, marker=".", ms=1.45, color=color,
                label=f"{label}    均值 {data.mean():.2f} ms")
        x = np.sort(data)
        dist.step(np.r_[x[0], x], np.arange(n+1)*100/n, where="post",
                  color=color, lw=1.35, ls="--" if i else "-")
        q = np.percentile(data, 95)
        dist.plot(q, 95, "o", mfc="white", mec=color, ms=4)
        dist.annotate(f"{q:.2f}", (q, 95), xytext=(6, -12), textcoords="offset points",
                      color=color, fontsize=8.5)
    fig.legend(*ax.get_legend_handles_labels(), ncol=2, loc="upper center",
               bbox_to_anchor=(.52, 1.013))
    return fig


def bottle_counts(fig, frames):
    """Use the true stored counts rather than top-two scores, including zeros."""
    from matplotlib.patches import Patch
    ax, table = fig.subplots(1, 2, gridspec_kw={"width_ratios": [2.65, 1]})
    fig.subplots_adjust(left=.225, right=.98, bottom=.21, top=.76, wspace=.09)
    data, labels = [], []
    for m, name in MODELS.items():
        for t in THRESHOLDS:
            sample = frames[(frames.model == m) & (frames.threshold == t)].sort_values("frame")
            data.append(sample.bottle.to_numpy())
            labels.append(f"{name}    {t:.2f}")
    a = np.minimum(data, 3)
    colors = ["#E1E6EB", NAVY, "#DB762F", "#685191"]
    keys = ["0 框", "1 框", "2 框", "≥3 框"]
    n = a.shape[1]
    for i, row in enumerate(a):
        edges = np.r_[0, np.flatnonzero(np.diff(row))+1, n]
        for l, r in zip(edges, edges[1:]):
            ax.barh(i, r-l, left=l-.5, height=.76, color=colors[row[l]], lw=0)
    ax.set(ylim=(3.5, -.5), xlim=(-.5, n-.5), xlabel="帧序号")
    ax.xaxis.set_major_locator(MaxNLocator(nbins=6, integer=True))
    ax.set_yticks(range(4), labels)
    ax.tick_params(axis="y", length=0, pad=7)
    ax.spines["left"].set_visible(False)
    panel(ax, "a", "逐帧瓶类框数")
    panel(table, "b", "帧数统计")
    table.set(xlim=(-.5, 3.5), ylim=(3.5, -.5))
    table.set_yticks([])
    table.set_xticks(range(4), ["0", "1", "2", "≥3"])
    table.set_xlabel("每帧瓶类框数")
    table.spines["left"].set_visible(False)
    for i in range(4):
        for k in range(4):
            table.text(k, i, str(np.sum(a[i] == k)), ha="center", va="center", fontsize=9.7)
    for axis in [ax, table]:
        axis.axhline(1.5, color="#AEB8C3", lw=.5)
    fig.legend(handles=[Patch(color=c, label=key) for c, key in zip(colors, keys)],
               ncol=4, loc="upper center", bbox_to_anchor=(.54, 1.008), handlelength=1.5)
    return fig


def geometry(fig, data, idx, cutoff):
    from matplotlib.patches import Polygon
    axs = fig.subplots(1, 2)
    fig.subplots_adjust(left=.095, right=.98, top=.84, bottom=.17, wspace=.2)
    boxes = data[(data.frame == idx) & (data.class_name == "bottle") & (data.confidence >= cutoff)]
    corners = []
    for ax, (model, title), letter in zip(axs, MODELS.items(), "ab"):
        group = boxes[boxes.model == model].sort_values("confidence", ascending=False)
        panel(ax, letter, title)
        ax.grid()
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("图像横坐标（px）")
        for k, row in enumerate(group.itertuples()):
            c, s = np.cos(row.angle_rad), np.sin(row.angle_rad)
            offsets = np.array([[-1,-1], [1,-1], [1,1], [-1,1]]) * [row.width/2, row.height/2]
            pts = offsets @ np.array([[c,s],[-s,c]]) + [row.center_x, row.center_y]
            corners.extend(pts)
            color = [NAVY, RED, TEAL, "#754C87"][k % 4]
            ax.add_patch(Polygon(pts, closed=True, ec=color, fc="none", lw=1.25, ls="--" if k%2 else "-"))
            ax.plot(row.center_x, row.center_y, "+", ms=7, mew=1.2, color=color)
            ax.plot([], [], color=color, ls="--" if k%2 else "-", label=f"框 {k+1}   {row.confidence:.3f}")
        if len(group):
            ax.legend(loc="upper center", ncol=min(2, len(group)), columnspacing=1.1, handlelength=1.2,
                      handletextpad=.4, fontsize=8.3)
    pts = np.asarray(corners)
    u, v = np.mean([pts.min(axis=0), pts.max(axis=0)], axis=0)
    length = max(np.ptp(pts[:, 0])*1.2, np.ptp(pts[:, 1])*2.4, 10)
    for ax in axs:
        ax.set(xlim=(u-length/2, u+length/2), ylim=(v+.26*length, v-.4*length))
        ax.xaxis.set_major_locator(MaxNLocator(5))
        ax.yaxis.set_major_locator(MaxNLocator(4))
    axs[0].set_ylabel("图像纵坐标（px）")
    return fig


def count_agreement(bottle, expected):
    """Count agreement cannot establish object-level correctness."""
    rows = []
    for (m, t), group in bottle.groupby(["model", "threshold"]):
        errors = group.bottle.to_numpy() - expected
        rows.append(dict(model=m, threshold=t, expected=expected, frames=len(group),
                         fewer=int((errors < 0).sum()), same=int((errors == 0).sum()),
                         more=int((errors > 0).sum()), agreement=(errors == 0).mean(),
                         mae=np.abs(errors).mean()))
    return pd.DataFrame(rows)


def export(root, out, expected=None):
    meta, scores, latency, frames, data = read_batch(root)
    n = meta["frames"]
    out.mkdir(parents=True, exist_ok=False)
    grid = np.arange(200, 901)/1000
    sweep = np.array([counts(scores, t) for t in grid])
    pd.DataFrame([[t, m, *a] for t, pair in zip(grid, sweep) for m, a in zip(MODELS, pair)],
                 columns=["threshold", "model", *CLASSES, "one_each_frames", "multiple_same_class_frames"]
                 ).to_csv(out / "threshold_sweep.csv", index=False)
    bottle = frames[["frame", "time_s", "model", "threshold", "bottle"]]
    bottle.to_csv(out / "bottle_counts.csv", index=False)
    if expected is not None:
        count_agreement(bottle, expected).to_csv(out / "count_agreement.csv", index=False)
    batch = root.name
    mode = "并发" if meta["settings"].get("parallel") else "交替"
    items = [
        ("01_categories", "两种置信度阈值下各类别预测框的出现频率", prevalence, (scores,),
         ["每类按至少出现一个该类框的帧数统计。同类多框指任一类别在同帧出现两个或更多框。",
          "上述条件可以重叠。帧占比的分母为全部采集帧，框数与实物数量需分别核对。"]),
        ("02_confidence", "逐帧最高置信度的类别分布", confidence, (scores,),
         ["每帧每类取最高置信度，未保存该类候选框的帧不进入分布。虚线标出 0.25 和 0.60。",
          "细线表示第 5 至第 95 百分位，粗线表示四分位间距，空心圆表示中位数。散点仅纵向错开。"]),
        ("03_threshold", "GC-YOLO 的置信度阈值敏感性", sensitivity, (grid, sweep, n),
         ["对已保存的框按置信度重新筛选，阈值从 0.20 到 0.90，步长 0.001。虚线标出原统计阈值。",
          "三类各一框只描述输出数量。判断是否找对物体，还需将预测框与独立真值逐一匹配。"]),
        ("04_latency", "双模型逐帧预测耗时及累积分布", timing, (latency,),
         [f"两模型{mode}运行，每个模型计入 {n} 次预测。每帧耗时只取一次，排除预热、采集、传输与绘图。",
          "右图给出耗时不超过横轴取值的帧占比。空心圆标出第 95 百分位耗时，单位为毫秒。"]),
        ("05_bottles", "每帧瓶类预测框数量及时间分布", bottle_counts, (frames,),
         ["左图按相机采集顺序排列，模型名右侧为置信度阈值。右表分别统计各档瓶框数量对应的帧数。",
          "同帧两个瓶框可能对应两只瓶子，也可能覆盖同一物体。连续帧内的框数不代表独立样本量。"]),
    ]
    for threshold in (.60, .25):
        candidates = bottle[(bottle.threshold == threshold) & (bottle.bottle >= 2)]
        if len(candidates):
            idx = int(candidates.frame.min())
            items.append(("06_bottle_geometry", "同一帧内瓶类旋转框的空间关系", geometry,
                          (data, idx, threshold),
                          [f"选取阈值 {threshold:.2f} 下首次出现多个瓶框的第 {idx} 号帧（从 0 编号）。按旋转框坐标还原，纵轴向下。",
                           "图中未叠加原图。十字表示框中心，图例按置信度降序编号。仅凭预测框无法确定实物数量。"]))
            break

    captions = [f"# 视觉实验图注 · {batch}", "",
                f"数据来自 {meta['source']}，连续 {n} 帧，{mode}推理。未提供物体真值，只报告模型输出。"]
    for i, (name, title, draw, args, notes) in enumerate(items, 1):
        fig = plt.figure(figsize=(170*MM, 85*MM))
        draw(fig, *args)
        for fmt in ["pdf", "svg", "png"]:
            fig.savefig(out / f"{name}.{fmt}", dpi=600)
        plt.close(fig)
        captions.extend(["", f"## 图 {i}　{title}", "", *notes])
    (out / "图注.md").write_text("\n".join(captions)+"\n", encoding="utf-8")
    with PdfPages(out / "视觉实验图集.pdf") as pdf:
        for base in range(0, len(items), 2):
            page = plt.figure(figsize=(210*MM, 297*MM))
            page.text(.096, .952, "视觉检测实验", fontsize=14, fontweight="bold")
            page.text(.905, .952, f"{batch}   /   {n} 帧   /   {mode}推理",
                      ha="right", fontsize=9, color=GREY)
            for y in [.932, .508, .079]:
                page.add_artist(Line2D([.096,.905], [y,y], lw=.65, color="#A4B4C4", transform=page.transFigure))
            for k, (_, title, draw, args, notes) in enumerate(items[base:base+2]):
                top = .9 - k*.424
                page.text(.096, top, f"图 {base+k+1}    {title}", fontsize=11.4, color=NAVY)
                slot = page.add_gridspec(3, 3, width_ratios=[.095, .81, .095],
                                          height_ratios=[1-top+.016, .286, top-.302],
                                          hspace=0, wspace=0)
                draw(page.add_subfigure(slot[1, 1]), *args)
                for j, line in enumerate(notes):
                    page.text(.096, top-.331-j*.021, line, fontsize=9.1, color=GREY)
            page.text(.096, .05, "连续帧的描述性统计，未使用独立真值标注。", fontsize=8.5, color=GREY)
            page.text(.905, .05, f"{base//2+1}  /  {(len(items)+1)//2}", fontsize=9, ha="right")
            pdf.savefig(page)
            plt.close(page)
    shutil.copyfile(__file__, out / "plot_detection_stats.py")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path, help="含 summary.json、frames.csv 和 detections.csv 的目录")
    parser.add_argument("--output", type=Path, help="新建的导出目录")
    parser.add_argument("--bottles", type=int, help="仅当整批实物瓶数固定且已核实，填写瓶数以计算计数误差")
    args = parser.parse_args()
    if args.bottles is not None and args.bottles < 0:
        parser.error("瓶数不能为负")
    with tempfile.TemporaryDirectory() as directory:
        configure(directory)
        export(args.batch, args.output or args.batch / "figures", args.bottles)
