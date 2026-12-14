"""Plots for independent per-attempt checks and measured progress intervals."""
from pathlib import Path
from .review_data import CLASSES, EMPTY, FAILURE_NAMES, PHASE_NAMES, durations


def rates(values):
    return [(sum(v[i] == '1' for v in values), sum(v[i] != '' for v in values)) for i in (1, 2)]


def outcomes(values):
    bins = [0]*5
    for v in values:
        if '' in v:
            bins[4] += 1
        elif v[1] == '0':
            bins[0] += 1
        elif v[2] == '0':
            bins[1] += 1
        elif v[0] == '0':
            bins[2] += 1
        else:
            bins[3] += 1
    return bins


def render(log, kind, stream, fmt='png', dpi=155):
    if fmt not in ('png', 'pdf'):
        raise ValueError('请选择 PNG 或 PDF 格式。')
    import matplotlib as mpl
    from matplotlib import font_manager
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.ticker import MaxNLocator
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    font = next((s for s in ('Noto Serif CJK SC','Noto Serif CJK JP','Noto Sans CJK JP','SimSun')
                 if s in fonts), None)
    if not font:
        raise ValueError('未找到中文字体，请安装 Noto CJK。')
    labels = [log.labels.get(k, EMPTY) for k in log.attempts]
    n = len(labels)
    pending = sum('' in v for v in labels)
    titles = ('各类抓取与正确落箱率', '抓放阶段耗时分布', '人工核对结果分布', '逐次控制与人工核对结果', '不可达与失败原因统计')
    with mpl.rc_context({'font.family':font, 'font.size':9.5, 'axes.spines.right':False,
                         'axes.spines.top':False, 'axes.unicode_minus':False, 'legend.frameon':False}):
        fig = Figure(figsize=(8.1,4.9))
        FigureCanvasAgg(fig)
        fig.text(.048,.922,titles[kind],fontsize=14,color='#173C57')
        fig.text(.953,.925,f'共 {n} 次尝试     待核对 {pending} 次',ha='right',fontsize=9.5)
        fig.text(.048,.866,log.run_id,fontsize=8.4,color='#516475')
        colors = ('#1E6292','#008272')
        if kind == 0:
            if not any(v[1] or v[2] for v in labels):
                raise ValueError('还没有核对抓取或放置结果。请先在“逐次核对”中填写。')
            ax = fig.add_axes([.105,.19,.84,.56])
            groups = list(dict.fromkeys([*CLASSES, *(a['category'] for a in log.attempts.values())]))
            for x, category in enumerate(groups):
                subset = [log.labels.get(k, EMPTY) for k,a in log.attempts.items() if a['category']==category]
                for j,(hits,total) in enumerate(rates(subset)):
                    pos = x+(j-.5)*.38
                    height = 100*hits/total if total else 0
                    ax.bar(pos,height,width=.34,color=colors[j],label=('抓取成功','正确落箱')[j] if x==0 else None)
                    text = f'{height:.1f}%\n{hits}/{total}' if total else '无数据'
                    ax.text(pos,height+2,text,ha='center',va='bottom',fontsize=8.4)
            ax.set_xticks(range(len(groups)))
            ax.set_xticklabels([CLASSES.get(k,k) for k in groups])
            ax.set(ylim=(0,125),ylabel='成功率（%）')
            ax.set_yticks(range(0,101,20))
            ax.legend(ncol=2,loc='lower center',bbox_to_anchor=(.5,1.0))
            note = '按预测类别分组。各项以该项已核对的尝试为分母，标注为成功次数 / 已核对次数。'
        elif kind == 1:
            ax = fig.add_axes([.11,.215,.84,.58])
            samples = [[t for t in values if t is not None] for values in zip(*(durations(a) for a in log.attempts.values()))]
            if not any(samples):
                raise ValueError('尚无完整的相邻阶段时间戳。')
            for x, values in enumerate(samples):
                if values:
                    ax.boxplot([values],positions=[x],widths=.49,patch_artist=True,showfliers=False,
                               boxprops={'facecolor':'#C6DFEC','edgecolor':colors[0]},
                               medianprops={'color':'#923F18','linewidth':1.5})
                    ax.scatter([x+((i*7)%17-8)*.014 for i in range(len(values))],values,
                               s=12,alpha=.72,color=colors[0],zorder=3)
            ax.set_xlim(-.5,5.5)
            ax.set_ylim(bottom=0)
            ax.set_xticks(range(len(samples)))
            ax.set_xticklabels([f'{name}\nn = {len(v)}' for name,v in zip(PHASE_NAMES,samples)],fontsize=8.8)
            ax.set_ylabel('阶段耗时（s）')
            note = '按相邻进度事件计时。点为实测值，箱体为四分位区间，横线为中位数。缺失的区间不计入。'
        elif kind in (2,4):
            ax = fig.add_axes([.265,.185,.665,.61])
            counts = outcomes(labels) if kind==2 else list(log.failure_counts().values())
            names = ['抓取失败','抓起后未正确落箱','正确落箱但类别错','三项通过','待核对'] if kind==2 else list(FAILURE_NAMES.values())
            ax.barh(range(len(counts)),counts,color=['#AA472B','#D98944','#9574A8','#008272','#98ADBD'],height=.58)
            ax.set_yticks(range(len(counts)))
            ax.set_yticklabels(names)
            for i,c in enumerate(counts):
                ax.text(c+max(counts)*.02,i,str(c),va='center')
            ax.invert_yaxis()
            ax.set_xlim(0,max(1,max(counts))*1.15)
            ax.xaxis.set_major_locator(MaxNLocator(integer=True))
            ax.set_xlabel('抓取尝试次数')
            note = '按人工核对结果互斥计数。三项中任一项缺失均列入待核对。重复抓取分别计次。'
            if kind==4:
                ax.set_xlabel('事件数')
                note = '不可达按跳过的目标编号计，规划失败按尝试计。抓取、放置失败取人工核对，未确认不计。'
        else:
            from matplotlib.colors import ListedColormap
            from matplotlib.patches import Patch
            ax = fig.add_axes([.16,.25,.79,.49])
            states = {'controller_success':'1', 'controller_failure':'0', 'exception':'0'}
            color_map = ['#D9E1E8', '#BF5429', '#007866']
            matrix = [[{'':0, '0':1, '1':2}[v] for v in (states.get(a['status'], ''), *values)]
                      for a,values in zip(log.attempts.values(), labels)]
            ax.imshow(list(zip(*matrix)), cmap=ListedColormap(color_map),
                      vmin=0, vmax=2, aspect='auto', interpolation='nearest')
            ax.set_yticks(range(4))
            ax.set_yticklabels(['控制完成','类别正确','抓取成功','正确落箱'])
            ticks = range(0,n,max(1,(n+17)//18))
            ax.set_xticks(list(ticks))
            ax.set_xticklabels([str(i+1) for i in ticks])
            ax.set_xlabel('尝试序号（按开始时间排列）')
            if n <= 80:
                ax.set_xticks([i+.5 for i in range(n-1)], minor=True)
            ax.set_yticks([.5,1.5,2.5],minor=True)
            ax.tick_params(which='minor',length=0)
            ax.grid(which='minor',color='white',lw=.85)
            ax.legend(handles=[Patch(color=c,label=s) for c,s in zip(color_map,('待确认或未结束','否','是'))],
                      loc='lower center',bbox_to_anchor=(.5,1.03),ncol=3)
            note = '每列为一次抓取尝试。首行记录控制流程，其余三行来自人工核对。'
        if kind != 3:
            ax.set_axisbelow(True)
            ax.grid(axis='x' if kind==2 else 'y',color='#D5E1E8',lw=.6)
        fig.text(.048,.048,note,fontsize=8.4,color='#385266')
        if fmt=='pdf':
            from matplotlib.backends.backend_cairo import FigureCanvasCairo
            FigureCanvasCairo(fig).print_pdf(str(stream) if isinstance(stream,Path) else stream)
        else:
            fig.savefig(stream,format=fmt,dpi=dpi)
        fig.clear()
