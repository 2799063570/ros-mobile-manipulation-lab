"""Record a camera once and replay each decoded frame through both detectors."""
import csv
import math
import os
import statistics
from pathlib import Path
from queue import Empty, Full, Queue
import shutil
import time
from threading import Event

import cv2
import numpy as np

from .detection_experiment import MODELS
from .paired_joints import save_json


def video_writer(path, fps, width, height):
    if width % 2 or height % 2 or not math.isfinite(fps) or fps <= 0:
        raise ValueError('视频宽高必须为偶数，帧率必须为正')
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'MJPG'), fps, (width, height))
    if not writer.isOpened():
        raise IOError('无法写入 MJPG 视频 ' + str(path))
    return writer


def check_space(path):
    if shutil.disk_usage(path).free < 256 * 1024**2:
        raise IOError('剩余空间不足 256 MiB，已停止写入 ' + str(path))


def record_camera(folder, topic, stop, progress, fps=30):
    import rospy
    from sensor_msgs.msg import Image
    from aubo_perception.image_codec import image_message_to_bgr

    folder.mkdir(parents=True)
    path = folder / 'source.avi'
    pending = Queue(maxsize=60)
    dropped = [0]

    def receive(message):
        try:
            pending.put_nowait(message)
        except Full:
            dropped[0] += 1

    sub = rospy.Subscriber(topic, Image, receive, buff_size=2**24)
    writer = None
    count = 0
    try:
        with (folder / 'timestamps.csv').open('x', newline='') as file:
            table = csv.writer(file)
            table.writerow(['frame', 'source_stamp_ns', 'seq'])
            while not stop.is_set() and not rospy.is_shutdown():
                try:
                    msg = pending.get(timeout=.25 if count else 5)
                except Empty:
                    if not count:
                        raise RuntimeError('5 秒内未收到相机图像，请检查 ' + topic)
                    continue
                frame = image_message_to_bgr(msg)
                if writer is None:
                    shape = frame.shape
                    writer = video_writer(path, fps, msg.width, msg.height)
                if frame.shape != shape:
                    raise ValueError('录制过程中相机分辨率变化')
                if count % 30 == 0:
                    check_space(folder)
                writer.write(frame)
                table.writerow([count, msg.header.stamp.to_nsec(), msg.header.seq])
                count += 1
                if count == 1 or count % 6 == 0:
                    progress(frame, count, dropped[0])
    finally:
        sub.unregister()
        if writer is not None:
            writer.release()
    if not count:
        raise ValueError('未录到视频帧')
    save_json(folder / 'recording.json', dict(topic=topic, frames=count, nominal_fps=fps,
                                             queue_overflows=dropped[0]))
    return path, count, dropped[0]


CLASSES = ('bottle', 'can', 'box')
BOX_FIELDS = ('class_id', 'class_name', 'confidence', 'center_x', 'center_y',
              'width', 'height', 'angle', 'orientation_valid')


def box_table(stream):
    table = csv.writer(stream)
    table.writerow(['frame', 'time_s', 'model', *('angle_rad' if k == 'angle' else k for k in BOX_FIELDS)])
    return table


def frame_row(index, seconds, method, predictions, meta, cutoff):
    visible = [obj for obj in predictions if obj['confidence'] >= cutoff]
    return dict(frame=index, time_s=seconds, model=method, count=len(visible),
                **{name: sum(o['class_name'] == name for o in visible) for name in CLASSES},
                mean_confidence=statistics.mean(o['confidence'] for o in visible) if visible else None,
                predict_ms=meta['inference_ms'][method], pair_ms=meta['pair_ms'])


def make_summary(rows):
    models = []
    for method in MODELS:
        group = [r for r in rows if r['model'] == method]
        times = [r['predict_ms'] for r in group]
        total = sum(r['count'] for r in group)
        models.append(dict(model=method, frames=len(group), detections=total,
                           empty_frames=sum(r['count'] == 0 for r in group),
                           **{key: sum(r[key] for r in group) for key in CLASSES},
                           mean_confidence=(sum(r['count'] * (r['mean_confidence'] or 0)
                                                for r in group) / total if total else None),
                           mean_ms=float(np.mean(times)), median_ms=float(np.median(times)),
                           p95_ms=float(np.percentile(times, 95))))
    paired = [r['pair_ms'] for r in rows[::2]]
    return dict(models=models, frames=len(paired), pair_mean_ms=float(np.mean(paired)),
                pair_p95_ms=float(np.percentile(paired, 95)),
                pair_fps=1000 / float(np.mean(paired)) if sum(paired) else None)


def compare_video(path, folder, predict, stop, progress):
    """predict(frame, index, seconds) returns a capture record and the two previews."""
    path = Path(path)
    capture = cv2.VideoCapture(str(path))
    writer = None
    rows = []
    count = 0
    try:
        if not capture.isOpened():
            raise ValueError('无法打开视频 ' + str(path))
        fps = capture.get(cv2.CAP_PROP_FPS)
        expected = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        if not math.isfinite(fps) or fps <= 0:
            raise ValueError('源视频缺少有效帧率')
        folder.mkdir(parents=True)
        captures = folder / 'captures'
        samples = folder / 'samples'
        samples.mkdir()
        with (folder / 'frames.csv').open('x', newline='') as stream, \
                (folder / 'detections.csv').open('x', newline='') as boxes:
            objects = box_table(boxes)
            last_update = 0
            while not stop.is_set():
                ok, frame = capture.read()
                if not ok:
                    break
                if count % 30 == 0:
                    check_space(folder)
                h, w = frame.shape[:2]
                seconds = count / fps
                key = f'frame_{count:07d}'
                record, images = predict(frame, count, seconds)
                meta = record['metadata']
                cutoff = meta['display_confidence']
                config = dict(weights=meta['models'], settings=meta['settings'], display_confidence=cutoff)
                if count == 0:
                    size = (w, h)
                    initial = config
                    writer = video_writer(folder / 'comparison.avi', fps, 2*w, h+40)
                elif size != (w, h) or config != initial:
                    raise ValueError('视频分辨率或推理配置在实验中发生变化')
                target = captures / key
                target.mkdir(parents=True)
                save_json(target / 'capture.json', dict(record, capture_id=key, video_time_s=seconds))
                if count % max(1, round(fps)) == 0 and not cv2.imwrite(str(samples / (key+'.png')), frame):
                    raise IOError('保存标注用原图失败')
                panels = []
                for method, title in MODELS.items():
                    predictions = record['predictions'][method]
                    for obj in predictions:
                        objects.writerow([count, seconds, method, *(obj[k] for k in BOX_FIELDS)])
                    row = frame_row(count, seconds, method, predictions, meta, cutoff)
                    if not rows:
                        table = csv.DictWriter(stream, fieldnames=list(row))
                        table.writeheader()
                    table.writerow(row)
                    rows.append(row)
                    panel = cv2.copyMakeBorder(images[method], 40, 0, 0, 0, cv2.BORDER_CONSTANT)
                    cv2.putText(panel, f'{title}    #{count}    n={row["count"]}    {row["predict_ms"]:.1f} ms',
                                (10, 27), cv2.FONT_HERSHEY_SIMPLEX, min(.65, w/750), (255, 255, 255), 1, cv2.LINE_AA)
                    panels.append(panel)
                writer.write(np.hstack(panels))
                count += 1
                if time.monotonic() - last_update > .15 or count == expected:
                    progress((record, images), count, expected)
                    last_update = time.monotonic()
    finally:
        capture.release()
        if writer is not None:
            writer.release()
    if stop.is_set():
        raise RuntimeError(f'已中止，保留 {count} 帧的部分记录于 {folder}')
    if not count or (expected > 0 and count != expected):
        raise ValueError(f'视频解码帧数异常，已读取 {count}，容器报告 {expected}，请检查源视频')
    result = make_summary(rows)
    result.update(source=str(path), source_fps=fps, **initial)
    with (folder / 'models.csv').open('x', newline='') as file:
        table = csv.DictWriter(file, fieldnames=list(result['models'][0]))
        table.writeheader()
        table.writerows(result['models'])
    save_json(folder / 'summary.json', result)
    return result


def camera_messages(topic, stop):
    """Yield unmodified Image messages. Unsubscribe before any model calls."""
    import rospy
    from sensor_msgs.msg import Image

    pending = Queue(maxsize=60)
    overflow = Event()

    def receive(msg):
        try:
            pending.put_nowait(msg)
        except Full:
            overflow.set()

    sub = rospy.Subscriber(topic, Image, receive, buff_size=2**24)
    try:
        while not stop.is_set() and not rospy.is_shutdown():
            if overflow.is_set():
                raise RuntimeError('相机接收队列溢出，请重新采集')
            try:
                yield pending.get(timeout=5)
            except Empty:
                raise RuntimeError('5 秒未收到图像，请检查 ' + topic) from None
    finally:
        sub.unregister()


def video_messages(path):
    import rospy
    from sensor_msgs.msg import Image
    from aubo_perception.image_codec import bgr_to_image_message

    cap = cv2.VideoCapture(str(path))
    try:
        fps = cap.get(cv2.CAP_PROP_FPS)
        if not cap.isOpened() or not math.isfinite(fps) or fps <= 0:
            raise ValueError('无法读取视频或视频帧率无效')
        index = 0
        while True:
            ok, frame = cap.read()
            if not ok:
                return
            msg = Image()
            msg.header.seq = index
            msg.header.frame_id = 'offline_video'
            msg.header.stamp = rospy.Time.from_sec(index / fps)
            yield bgr_to_image_message(frame, msg)
            index += 1
    finally:
        cap.release()


def fixed_statistics(folder, source, messages, count, predict, stop, progress, warmup=3):
    """Cache exactly count RGB messages, then measure both models without rendering."""
    start = time.monotonic()
    frames = []
    try:
        if count < 1:
            raise ValueError('帧数必须为正')
        for msg in messages:
            if stop.is_set():
                break
            if not frames:
                available = os.sysconf('SC_AVPHYS_PAGES') * os.sysconf('SC_PAGE_SIZE')
                if count * len(msg.data) > available // 2:
                    raise ValueError('缓存预计超过空闲内存的一半，请降低采集帧数')
                shape = (msg.width, msg.height, msg.encoding)
            if (msg.width, msg.height, msg.encoding) != shape:
                raise ValueError('采集过程中分辨率或图像编码发生变化')
            if frames and msg.header.stamp.to_nsec() <= frames[-1].header.stamp.to_nsec():
                raise ValueError('源图像时间戳重复或倒退，请重新采集')
            frames.append(msg)
            if len(frames) % 10 == 0 or len(frames) == count:
                progress(f'缓存原图 · {len(frames)} / {count}')
            if len(frames) == count:
                break
    finally:
        messages.close()
    if stop.is_set():
        raise RuntimeError('已中止采集')
    if len(frames) != count:
        raise ValueError(f'只读取到 {len(frames)} 帧，未达到指定的 {count} 帧')
    collected = time.monotonic()
    stamps = [frame.header.stamp.to_nsec() for frame in frames]
    seq = [frame.header.seq for frame in frames]
    progress('双模型预热中…')
    for _ in range(warmup):
        if stop.is_set():
            raise RuntimeError('已中止预热')
        predict(frames[0])
    ready = time.monotonic()
    results = []
    for i, frame in enumerate(frames):
        if stop.is_set():
            raise RuntimeError('已中止统计')
        record = predict(frame)
        meta = record['metadata']
        if meta.get('render') is not False:
            raise ValueError('统计服务未关闭渲染，请重启检测节点')
        if i == 0:
            settings, weights = meta['settings'], meta['models']
            if settings['confidence'] > .25:
                raise ValueError('统计 0.25 阈值时，推理最低置信度必须 ≤ 0.25')
        elif settings != meta['settings'] or weights != meta['models']:
            raise ValueError('两次预测之间模型或推理配置发生变化')
        results.append(record)
        if (i+1) % 10 == 0 or i+1 == count:
            progress(f'无渲染预测 · {i+1} / {count}')
    measured = time.monotonic()
    frames.clear()
    if stop.is_set():
        raise RuntimeError('已中止统计')
    progress('汇总两个阈值的结果…')
    folder.mkdir(parents=True)
    check_space(folder)
    summaries = []
    with (folder / 'detections.csv').open('x', newline='') as boxes, \
            (folder / 'frames.csv').open('x', newline='') as stream:
        objects = box_table(boxes)
        table = None
        for threshold in (.25, .60):
            rows = []
            for i, record in enumerate(results):
                meta = record['metadata']
                seconds = (stamps[i] - stamps[0]) / 1e9
                for method in MODELS:
                    preds = record['predictions'][method]
                    if threshold == .25:
                        for obj in preds:
                            objects.writerow([i, seconds, method, *(obj[k] for k in BOX_FIELDS)])
                    row = frame_row(i, seconds, method, preds, meta, threshold)
                    row.update(threshold=threshold, stamp_ns=stamps[i], seq=seq[i],
                               submitted_first=meta['order'][0])
                    if table is None:
                        table = csv.DictWriter(stream, fieldnames=list(row))
                        table.writeheader()
                    table.writerow(row)
                    rows.append(row)
            report = make_summary(rows)
            for model in report['models']:
                group = [r for r in rows if r['model'] == model['model']]
                model.update(threshold=threshold,
                             **{c+'_frames': sum(r[c] > 0 for r in group) for c in CLASSES},
                             one_each_frames=sum(all(r[c] == 1 for c in CLASSES) for r in group),
                             multiple_same_class_frames=sum(any(r[c] > 1 for c in CLASSES) for r in group))
                summaries.append(model)
    with (folder / 'models.csv').open('x', newline='') as file:
        table = csv.DictWriter(file, fieldnames=list(summaries[0]))
        table.writeheader()
        table.writerows(summaries)
    report.update(models=summaries, source=str(source), shape=shape, settings=settings, weights=weights,
                  render=False, warmup_pairs=warmup, source_span_s=(stamps[-1]-stamps[0])/1e9,
                  sequence_breaks=sum(b != a+1 for a, b in zip(seq, seq[1:])),
                  capture_s=collected-start, warmup_s=ready-collected, prediction_wall_s=measured-ready,
                  total_s=time.monotonic()-start)
    save_json(folder / 'summary.json', report)
    return report
