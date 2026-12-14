"""Save paired camera captures and score them against shared polygon annotations."""
import math
from pathlib import Path
import statistics
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from .paired_joints import read_json, save_json
from .run_directory import run_path

MODELS = {'yolo11n': 'YOLO11n-OBB', 'gc_yolo': 'GC-YOLO'}


def save_capture(root, record, images):
    root.mkdir(parents=True, exist_ok=True)
    target = run_path(root, 'detection')
    capture_id = target.name
    with TemporaryDirectory(prefix='.capture-', dir=str(root)) as directory:
        staging = Path(directory) / capture_id
        staging.mkdir()
        for name, image in images.items():
            if not cv2.imwrite(str(staging / (name + '.png')), image):
                raise IOError('Could not save ' + name)
        save_json(staging / 'capture.json', dict(record, capture_id=capture_id))
        staging.rename(target)
    return target


def category(value):
    return value.strip().lower()


def polygon(detection):
    angle = math.degrees(detection['angle']) if detection['orientation_valid'] else 0.0
    box = ((detection['center_x'], detection['center_y']), (detection['width'], detection['height']), angle)
    values = (*box[0], *box[1], angle)
    if not all(math.isfinite(value) for value in values) or min(box[1]) <= 0:
        raise ValueError('Invalid prediction box')
    return cv2.boxPoints(box)


def annotations(path, width, height, classes):
    labels = []
    for number, line in enumerate(path.read_text(encoding='utf-8-sig').splitlines(), 1):
        if not line.strip():
            continue
        try:
            index, *coords = line.split()
            index = int(index)
            values = [float(value) for value in coords]
            if not 0 <= index < len(classes) or not all(0 <= value <= 1 for value in values):
                raise ValueError()
            if len(values) == 4:
                x, y, w, h = values
                shape = cv2.boxPoints(((x * width, y * height), (w * width, h * height), 0))
            elif len(values) == 8:
                shape = np.asarray(values, dtype=np.float32).reshape(4, 2)
                shape *= (width, height)
                shape = cv2.convexHull(shape).reshape(-1, 2)
                if len(shape) != 4:
                    raise ValueError()
            else:
                raise ValueError()
            if cv2.contourArea(shape) <= 0:
                raise ValueError()
        except (ValueError, cv2.error):
            raise ValueError(f'{path}:{number}: expected a valid YOLO OBB or XYWH label') from None
        labels.append((classes[index], shape))
    return labels


def overlap(first, second):
    area, _ = cv2.intersectConvexConvex(first, second)
    first_area, second_area = cv2.contourArea(first), cv2.contourArea(second)
    area = max(0.0, min(area, first_area, second_area))
    return area / (first_area + second_area - area)


def match(ranked, threshold):
    used = set()
    hits = []
    for _, frame, overlaps in ranked:
        eligible = [(iou, idx) for idx, iou in enumerate(overlaps)
                    if (frame, idx) not in used and iou >= threshold]
        if eligible:
            used.add((frame, max(eligible)[1]))
        hits.append(bool(eligible))
    return hits


def average_precision(hits, total):
    if not total:
        return None
    if not hits:
        return 0.0
    true = np.cumsum(hits)
    recall = true / total
    precision = true / np.arange(1, len(hits) + 1)
    return float(np.mean([max(precision[recall >= r], default=0.0) for r in np.linspace(0, 1, 101)]))


def score(frames, method, classes, confidence, threshold):
    rows = []
    for name in classes:
        truth = {frame: [shape for category_name, shape in labels if category_name == name]
                 for frame, labels, _ in frames}
        ranked = []
        for frame, _, predictions in frames:
            for detection in predictions[method]:
                if category(detection['class_name']) != name:
                    continue
                confidence_value = float(detection['confidence'])
                if not 0 <= confidence_value <= 1:
                    raise ValueError('Invalid prediction confidence')
                shape = polygon(detection)
                ranked.append((confidence_value, frame, [overlap(shape, other) for other in truth[frame]]))
        ranked.sort(key=lambda entry: entry[0], reverse=True)
        total = sum(map(len, truth.values()))
        selected = [prediction for prediction in ranked if prediction[0] >= confidence]
        tp = sum(match(selected, threshold))
        ap = [average_precision(match(ranked, i / 100), total) for i in range(50, 100, 5)]
        rows.append(dict(model=method, category=name, ground_truth=total, tp=tp,
                         fp=len(selected) - tp, fn=total - tp, ap50=ap[0],
                         ap50_95=statistics.mean(ap) if total else None))
    return rows


def rates(row):
    tp, fp, fn = row['tp'], row['fp'], row['fn']
    row.update(precision=tp / (tp + fp) if tp + fp else None,
               recall=tp / (tp + fn) if tp + fn else None,
               f1=2 * tp / (2 * tp + fp + fn) if tp + fp + fn else None)
    return row


def summarize(root, label_dir=None, classes=(), confidence=.25, threshold=.50):
    classes = tuple(map(category, classes))
    if not 0 <= confidence <= 1 or not 0 < threshold <= 1:
        raise ValueError('Invalid confidence or IoU threshold')
    if label_dir is not None and (not label_dir.is_dir() or not classes or '' in classes
                                  or len(set(classes)) != len(classes)):
        raise ValueError('Provide an existing label directory and ordered, unique --classes')
    paths = sorted(root.glob('*/capture.json'))
    if not paths:
        raise ValueError('No saved captures in ' + str(root))
    frames, image_rows, missing, provenance = [], [], [], None
    for path in paths:
        record = read_json(path)
        capture_id = path.parent.name
        if record['schema_version'] != 1 or record['capture_id'] != capture_id:
            raise ValueError('Invalid capture manifest: ' + str(path))
        metadata = record['metadata']
        run = (metadata['settings'], {method: metadata['models'][method]['sha256'] for method in MODELS})
        if provenance is None:
            provenance = run
        if run != provenance:
            raise ValueError('Use separate batches for different models or inference settings')
        label_path = label_dir / (capture_id + '.txt') if label_dir is not None else None
        labeled = label_path is not None and label_path.is_file()
        if labeled:
            labels = annotations(label_path, record['width'], record['height'], classes)
            frames.append((capture_id, labels, record['predictions']))
        elif label_dir is not None:
            missing.append(capture_id)
        for method in MODELS:
            predictions = record['predictions'][method]
            unknown = {category(obj['class_name']) for obj in predictions} - set(classes)
            if labeled and unknown:
                raise ValueError('Prediction classes missing from --classes: ' + ', '.join(sorted(unknown)))
            scores = [obj['confidence'] for obj in predictions if obj['confidence'] >= confidence]
            image_rows.append(dict(capture_id=capture_id, model=method, labeled=labeled, count=len(scores),
                                   mean_confidence=statistics.mean(scores) if scores else None,
                                   inference_ms=metadata['inference_ms'][method]))
    if confidence < provenance[0]['confidence']:
        raise ValueError('Analysis confidence is below the saved prediction cutoff')
    per_class, overview = [], []
    for method in MODELS:
        model_images = [row for row in image_rows if row['model'] == method]
        rows = [rates(row) for row in score(frames, method, classes, confidence, threshold)] if frames else []
        per_class.extend(rows)
        durations = [row['inference_ms'] for row in model_images]
        overview.append(dict(model=method, frames=len(model_images), labeled_frames=len(frames),
                             predictions=sum(row['count'] for row in model_images),
                             mean_ms=statistics.mean(durations), median_ms=statistics.median(durations),
                             p95_ms=float(np.percentile(durations, 95))))
        if rows:
            totals = {key: sum(row[key] for row in rows) for key in ('tp', 'fp', 'fn')}
            for key in ('ap50', 'ap50_95'):
                values = [row[key] for row in rows if row[key] is not None]
                totals['m' + key] = statistics.mean(values) if values else None
            overview[-1].update(rates(totals))
    return dict(models=overview, per_class=per_class, per_image=image_rows, missing_labels=missing,
                confidence_threshold=confidence, operating_iou=threshold, inference_settings=provenance[0],
                model_sha256=provenance[1])
