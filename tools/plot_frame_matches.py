#!/usr/bin/env python3
"""Compare matched-instance counts and FP/FN co-occurrence for a static scene."""
import argparse
from pathlib import Path
import tempfile

import numpy as np
import pandas as pd
from plot_detection_stats import (configure, MODELS, CLASSES, MM, INK, GREY,
                                  NAVY, plt, PdfPages, Line2D)
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch


def summarize(source):
    refs = pd.read_csv(source / 'reference.csv')
    frames = pd.read_csv(source / 'frames.csv')
    ids = {c: refs.loc[refs.class_name == c, 'id'].tolist() for c in CLASSES}
    if not refs.class_name.isin(CLASSES).all() or not all(ids.values()):
        raise ValueError('Expected bottles, cans and boxes in the reference layout')
    if not frames[refs.id].isin([0, 1]).all().all():
        raise ValueError('Expected binary match flags')
    if (frames[refs.id].sum(axis=1) != frames.matched).any():
        raise ValueError('Inconsistent object matches')
    if (frames[list(CLASSES)].sum(axis=1) != frames.matched + frames.extras).any():
        raise ValueError('Inconsistent prediction counts')
    summary, counts, errors = [], [], []
    for (t, model), group in frames.groupby(['threshold', 'model']):
        if not np.array_equal(np.sort(group.frame), np.arange(frames.frame.nunique())):
            raise ValueError('Missing or duplicate frame indices')
        for key, objects in [*ids.items(), ('all', list(refs.id))]:
            k = len(objects)
            predicted = group[key] if key != 'all' else group[list(CLASSES)].sum(axis=1)
            tp = group[objects].sum(axis=1)
            fp, fn = predicted - tp, k - tp
            if (fp < 0).any():
                raise ValueError('Negative false-positive count')
            info = dict(threshold=t, model=model, category=key, targets=k, frames=len(group))
            summary.append(dict(**info, tp=tp.sum(), fp=fp.sum(), fn=fn.sum(),
                                count_exact=(predicted == k).sum(), full=(tp == k).sum(), extra_frames=(fp > 0).sum(),
                                strict=((tp == k) & (fp == 0)).sum(),
                                recall=tp.sum()/(k*len(group)),
                                precision=tp.sum()/predicted.sum() if predicted.sum() else None,
                                f1=2*tp.sum()/(k*len(group)+predicted.sum())))
            for number in range(k+1):
                counts.append(dict(**info, matched=number, frequency=(tp == number).sum()))
            if key == 'all':
                for (missed, extra), amount in pd.DataFrame(dict(fn=fn, fp=fp)).value_counts().items():
                    errors.append(dict(**info, missed=missed, extra=extra, frequency=amount))
    return pd.DataFrame(summary), pd.DataFrame(counts), pd.DataFrame(errors)


def draw(t, summary, counts, errors):
    s = summary[summary.threshold == t].set_index(['category','model'])
    f = counts[counts.threshold == t]
    e = errors[errors.threshold == t]
    n = int(s.frames.iloc[0])
    k = int(s.loc[('all','gc_yolo'),'targets'])
    maxk = int(f[f.category != 'all'].targets.max())
    colors = (['#E5E8EC','#E29651','#76AED2','#154D79'] if maxk == 3 else
              plt.get_cmap('Blues')(np.linspace(.15,.92,maxk+1)))
    fig = plt.figure(figsize=(180*MM, 166*MM))
    fig.text(.05,.952,'多目标检测的逐帧匹配结果',fontsize=12.5)
    fig.text(.95,.952,f'置信度 ≥ {t:.2f}     IoU ≥ 0.50     每模型 {n} 帧',ha='right',color=GREY)
    for y in [.93,.103]:
        fig.add_artist(Line2D([.05,.95],[y,y],color='#A9BAC7',lw=.6,transform=fig.transFigure))
    fig.text(.05,.89,'(a)   各类别每帧匹配件数的分布',fontsize=10.5)
    fig.legend(handles=[Patch(fc=color,label=f'{i} 件') for i,color in enumerate(colors)],
               ncol=len(colors),loc='center right',bbox_to_anchor=(.96,.894),
               handlelength=1.2,handletextpad=.4,columnspacing=1)
    ax=fig.add_axes([.245,.571,.362,.244])
    table=fig.add_axes([.63,.571,.33,.244])
    ax.set(ylim=(5.5,-.5),xlim=(0,100))
    ax.set_xticks([0,25,50,75,100])
    ax.set_xlabel('帧占比（%）',labelpad=2)
    ax.set_yticks(range(6),[f'{cls}    {model}' for cls in CLASSES.values() for model in MODELS.values()])
    ax.tick_params(axis='y',length=0,pad=5)
    ax.spines['left'].set_visible(False)
    table.set(xlim=(-.5,maxk+2.7),ylim=(5.5,-.5))
    table.set_axis_off()
    for x,title in enumerate([f'{i} 件' for i in range(maxk+1)]+['多检','全对']):
        table.text(x,-.95,title,ha='center',va='center',fontsize=8.2)
    for i,cls in enumerate(CLASSES):
        for j,model in enumerate(MODELS):
            y=2*i+j
            group=f[(f.category==cls)&(f.model==model)].sort_values('matched')
            offset=0
            for row in group.itertuples():
                width=100*row.frequency/n
                ax.barh(y,width,height=.66,left=offset,color=colors[row.matched])
                offset+=width
                table.text(row.matched,y,str(row.frequency),ha='center',va='center',fontsize=9.5)
            assert np.isclose(offset,100)
            item=s.loc[(cls,model)]
            for x,key in enumerate(['extra_frames','strict']):
                table.text(maxk+1+x,y,str(int(item[key])),ha='center',va='center',color=NAVY)
    for y in [1.5,3.5]:
        for a in (ax,table):
            a.axhline(y,color='#B7C6D1',lw=.5)
    table.axvline(maxk+.5,color='#B7C6D1',lw=.5)
    fig.text(.795,.528,'表内数值均为帧数',ha='center',color=GREY,fontsize=8.4)
    fig.text(.05,.458,f'(b)   整帧 {k} 件目标的漏检与多检联合分布',fontsize=10.5)
    ny,nx=max(3,int(e.missed.max())+1),max(3,int(e.extra.max())+1)
    cmap=ListedColormap(['#F5F8FA','#DCF0EE','#98CFCE','#3F979D','#105560'])
    for j,(model,title) in enumerate(MODELS.items()):
        a=fig.add_axes([.122+j*.475,.197,.337,.192])
        h=np.zeros((ny,nx),dtype=int)
        for r in e[e.model==model].itertuples():
            h[r.missed,r.extra]=r.frequency
        assert h.sum()==n and h[0,0]==s.loc[('all',model),'strict']
        a.imshow(np.digitize(h,[.5,n*.05,n*.25,n*.5]),vmin=0,vmax=4,cmap=cmap,aspect='auto')
        a.set_xticks(range(nx))
        a.set_yticks(range(ny))
        a.set_xlabel('多检框数（FP）')
        a.set_ylabel('漏检件数（FN）')
        a.set_title(title,pad=5)
        a.tick_params(length=0)
        for y,x in np.ndindex(h.shape):
            v=h[y,x]
            a.text(x,y,str(v),color='white' if v>=n*.25 else (INK if v else '#8092A1'),
                   ha='center',va='center',fontsize=10)
        for x in range(1,nx): a.axvline(x-.5,color='white',lw=.9)
        for y in range(1,ny): a.axhline(y-.5,color='white',lw=.9)
        for spine in a.spines.values(): spine.set_visible(False)
    fig.text(.05,.065,'按同类别旋转框一对一匹配。“多检”为该类有多余框的帧数，“全对”为该类全部匹配且无多余框的帧数。',fontsize=8.8)
    fig.text(.05,.03,'下图数字为帧数，左上角为整帧无漏检、无多检的帧数。单一静态布局，参考框由抽样原图估计。',fontsize=8.8)
    return fig


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('evaluation',type=Path)
    p.add_argument('output',type=Path)
    a=p.parse_args()
    summary,counts,errors=summarize(a.evaluation)
    out=a.output
    out.mkdir(parents=True,exist_ok=False)
    for name,data in [('metrics',summary),('counts',counts),('errors',errors)]:
        data.to_csv(out/(name+'.csv'),index=False,encoding='utf-8-sig')
    with tempfile.TemporaryDirectory() as tmp, PdfPages(out/'多目标逐帧统计.pdf') as pdf:
        configure(tmp)
        for t in sorted(summary.threshold.unique(),reverse=True):
            fig=draw(t,summary,counts,errors)
            pdf.savefig(fig)
            stem=f'frame_matches_{round(t*100):03d}'
            fig.savefig(out/(stem+'.png'),dpi=600)
            fig.savefig(out/(stem+'.svg'))
            fig.savefig(out/(stem+'_preview.png'),dpi=160)
            plt.close(fig)
