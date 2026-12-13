#!/usr/bin/env python3
"""Score fixed_statistics output against a single stationary layout of oriented boxes."""
import argparse
from pathlib import Path
import json

import cv2
import numpy as np
import pandas as pd

MODELS = ['yolo11n', 'gc_yolo']
CLASSES = ['bottle', 'can', 'box']


def rect(x, y, w, h, degrees):
    if not np.isfinite([x, y, w, h, degrees]).all() or min(w, h) <= 0:
        raise ValueError("Invalid box geometry")
    return cv2.boxPoints(((float(x), float(y)), (float(w), float(h)), float(degrees)))


def iou(a, b):
    area = cv2.intersectConvexConvex(a, b)[0]
    return np.clip(area / (cv2.contourArea(a) + cv2.contourArea(b) - area), 0, 1)


def match(pred, ref, cutoff):
    """Match in descending confidence, at most one equal-class prediction per reference."""
    used = set()
    matches = []
    for det, overlap, inside in pred:
        best = int(overlap.argmax())
        candidates = [j for j, obj in enumerate(ref) if obj.class_name == det.class_name
                      and j not in used and overlap[j] >= cutoff]
        if candidates:
            j = max(candidates, key=lambda x: overlap[x])
            used.add(j)
            status = 'matched'
        else:
            j = best
            if not inside[j] and overlap[j] < cutoff:
                status = 'unassigned'
            elif det.class_name != ref[j].class_name:
                status = 'other_class'
            elif overlap[j] < cutoff:
                status = 'low_iou'
            else:
                status = 'duplicate'
        matches.append((det, j, overlap[j], status, inside[j]))
    return matches


def evaluate(root, reference, out):
    report = json.loads((root/'summary.json').read_text())
    n = report['frames']
    if report['settings']['confidence'] > .25:
        raise ValueError('Raw score cutoff must be at most .25')
    refs = pd.read_csv(reference)
    if refs.empty or refs.id.duplicated().any() or not refs.class_name.isin(CLASSES).all():
        raise ValueError('Check object IDs and class names')
    ref = list(refs.itertuples())
    shapes = [rect(r.cx, r.cy, r.w, r.h, r.angle_deg) for r in ref]
    expected = np.array([sum(r.class_name == c for r in ref) for c in CLASSES])
    df = pd.read_csv(root/'detections.csv')
    frames = pd.read_csv(root/'frames.csv')
    if len(frames) != 4*n or frames.groupby('frame').stamp_ns.nunique().ne(1).any():
        raise ValueError('Unpaired frames')
    keys = frames.set_index(['model','frame','threshold'], verify_integrity=True)
    pred = {(m, f): [] for m in MODELS for f in range(n)}
    for row in df[df.confidence >= .25].sort_values('confidence', ascending=False, kind='stable').itertuples():
        if row.class_name not in CLASSES:
            raise ValueError(row.class_name)
        a = rect(row.center_x,row.center_y,row.width,row.height,np.degrees(row.angle_rad))
        overlaps = np.array([iou(a,b) for b in shapes])
        inside = [cv2.pointPolygonTest(b,(row.center_x,row.center_y),False) >= 0 for b in shapes]
        pred[row.model, row.frame].append((row, overlaps, inside))
    summary, details, per_frame, objects, by_class = [], [], [], [], []
    for model in MODELS:
        for t in [.25,.6]:
            for cutoff in [.4,.5,.6]:
                hits = np.zeros((n,len(ref)), dtype=int)
                boxes = np.zeros((n,len(CLASSES)), dtype=int)
                for i in range(n):
                    selected = [item for item in pred[model,i] if item[0].confidence >= t]
                    ms = match(selected,ref,cutoff)
                    for r,j,v,status,inside in ms:
                        boxes[i,CLASSES.index(r.class_name)] += 1
                        if status == 'matched':
                            hits[i,j] += 1
                        if cutoff == .5:
                            details.append(dict(model=model,frame=i,threshold=t,detection_index=r.Index,
                                                label=r.class_name,confidence=r.confidence,nearest_or_matched=ref[j].id,
                                                iou=v,status=status,center_inside=inside))
                    if cutoff == .5:
                        saved = keys.loc[(model,i,t)]
                        assert (boxes[i] == saved[CLASSES].to_numpy()).all()
                        per_frame.append(dict(model=model,frame=i,threshold=t,ms=saved.predict_ms,
                                              **dict(zip(CLASSES,boxes[i])),**dict(zip(refs.id,hits[i])),
                                              matched=hits[i].sum(),extras=len(ms)-hits[i].sum()))
                assert hits.max() <= 1
                tp, total, truth = int(hits.sum()),int(boxes.sum()),n*len(ref)
                summary.append(dict(model=model,threshold=t,iou=cutoff,frames=n,targets=len(ref),
                                    tp=tp,fp=total-tp,fn=truth-tp,precision=tp/total if total else None,
                                    recall=tp/truth,f1=2*tp/(truth+total),
                                    mean_matches=tp/n,mean_predictions=total/n,
                                    total_exact=int((boxes.sum(axis=1)==len(ref)).sum()),
                                    class_counts_exact=int((boxes==expected).all(axis=1).sum()),
                                    all_matched=int((hits.sum(axis=1)==len(ref)).sum()),
                                    perfect=int(((hits.sum(axis=1)==len(ref))&(boxes.sum(axis=1)==len(ref))).sum()),
                                    count_mae=np.abs(boxes.sum(axis=1)-len(ref)).mean()))
                for j, obj in enumerate(ref):
                    objects.append(dict(model=model,threshold=t,iou=cutoff,id=obj.id,description=obj.description,
                                        matched=hits[:,j].sum(),frames=n,rate=hits[:,j].mean()))
                for k, c in enumerate(CLASSES):
                    ok=hits[:,refs.class_name==c].sum()
                    by_class.append(dict(model=model,threshold=t,iou=cutoff,category=c,expected=expected[k],
                                         mean_count=boxes[:,k].mean(),count_exact=(boxes[:,k]==expected[k]).sum(),
                                         count_mae=np.abs(boxes[:,k]-expected[k]).mean(),tp=ok,fp=boxes[:,k].sum()-ok,
                                         fn=n*expected[k]-ok))
    out.mkdir(parents=True,exist_ok=False)
    refs.to_csv(out/'reference.csv', index=False, encoding='utf-8-sig')
    for stem, rows in [('summary',summary),('objects',objects),('classes',by_class),('frames',per_frame),('matches',details)]:
        pd.DataFrame(rows).to_csv(out/(stem+'.csv'),index=False,encoding='utf-8-sig')
    print(pd.DataFrame(summary).round(4).to_string(index=False))


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('batch',type=Path)
    p.add_argument('reference',type=Path)
    p.add_argument('output',type=Path)
    args=p.parse_args()
    evaluate(args.batch,args.reference,args.output)
