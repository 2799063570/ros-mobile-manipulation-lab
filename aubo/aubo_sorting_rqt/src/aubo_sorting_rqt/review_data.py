"""Incremental, read-only event stream and independent operator labels."""
import csv
from collections import Counter
import fcntl
import json
import math
import os
import shutil
from pathlib import Path
from tempfile import NamedTemporaryFile

KEYS = ('class_correct', 'grasp_success', 'placed_correct')
EMPTY = ('', '', '')
FIELDS = ('attempt_id',) + KEYS
CLASSES = {'bottle': '瓶', 'can': '罐', 'box': '盒'}
# Same progress boundaries as chapter5_figures.attempt_intervals.
MARKERS = ('PREGRASP', 'DESCEND', 'LIFT', 'PREPLACE', 'PLACE', 'RETREAT', 'PICK_DONE')
PHASE_NAMES = ('接近', '下降与夹持', '抬升', '搬运', '放置与释放', '退离')
EVENT_FIELDS = ('wall_stamp', 'received_wall', 'kind', 'attempt_id', 'instance_id', 'stage',
                'description', 'status', 'elapsed_s', 'span_id', 'parent_span_id',
                'goal_id', 'action_status', 'error_code', 'error_string',
                'reason', 'frame_id', 'target_x', 'target_y', 'target_z')
FAILURE_NAMES = {'unreachable':'不可达', 'planning_failed':'规划失败',
                 'grasp_failed':'抓取失败', 'placement_failed':'放置失败'}
FAILURE_FIELDS = ('run_id', 'instance_id', 'attempt_id', 'predicted_class', 'failure_type',
                  'failure_name', 'source', 'stage', 'reason', 'wall_stamp',
                  'frame_id', 'target_x', 'target_y', 'target_z')
RAW_KINDS = ('joint_feedback', 'joint_feedback_sample', 'detections')
RAW_PREFIXES = tuple(('{"kind":' + space + '"' + kind + '"').encode()
                     for kind in RAW_KINDS for space in (' ', ''))


def durations(attempt):
    times = attempt['times']
    return tuple(times[b]-times[a] if a in times and b in times else None
                 for a, b in zip(MARKERS, MARKERS[1:]))


def validate(values):
    if len(values) != 3 or any(v not in ('', '0', '1') for v in values):
        raise ValueError('核对值应为 0、1 或空白')
    if values[1:] == ('0', '1'):
        raise ValueError('抓取失败与正确落箱冲突，请核对这一行。')


def read_labels(path):
    if not path.exists():
        return {}
    with path.open(encoding='utf-8-sig', newline='') as stream:
        rows = csv.DictReader(stream)
        if rows.fieldnames != list(FIELDS):
            raise ValueError('人工核对表列名不匹配，请检查 ' + str(path))
        result = {}
        for row in rows:
            key = row['attempt_id']
            if not key or key in result or None in row:
                raise ValueError('人工核对表有重复编号、空编号或多余列')
            values = tuple(row[k] for k in KEYS)
            validate(values)
            result[key] = values
        return result


def write_table(path, fields, rows):
    tmp = NamedTemporaryFile(mode='w', encoding='utf-8-sig', newline='', dir=path.parent, delete=False)
    try:
        with tmp:
            writer = csv.writer(tmp)
            writer.writerow(fields)
            writer.writerows(rows)
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


class ReviewLog:
    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()
        if self.path.is_dir():
            if (self.path / 'jsonl').is_dir():
                self.path /= 'jsonl'
            self.path /= 'events.jsonl'
        if self.path.name != 'events.jsonl' or not self.path.is_file():
            raise ValueError('请选择本轮 events.jsonl 文件或包含它的目录')
        self.label_path = self.path.with_name('attempt_reviews.csv')
        self.labels = read_labels(self.label_path)
        self.events = []
        self.manifest = {}
        self.algorithm = {}
        self._algorithm_size = 0
        self.attempts = {}
        self.skips = []
        self.offset = 0
        self.inode = self.path.stat().st_ino
        self.last_progress = ''
        self.run_id = ''

    def poll(self):
        # A live recorder creates events.jsonl before finishing the model hashes.
        manifest = self.path.with_name('manifest.json')
        if not self.manifest and manifest.is_file():
            try:
                self.manifest = json.loads(manifest.read_text(encoding='utf-8'))
            except json.JSONDecodeError:
                pass  # Retry while the recorder is writing the manifest.
        history = self.path.with_name('algorithm_history.csv')
        if history.is_file() and history.stat().st_size != self._algorithm_size:
            data = history.read_bytes()
            if data.endswith(b'\n'):
                rows = list(csv.DictReader(data.decode('utf-8-sig').splitlines()))
                self.algorithm = rows[-1] if rows else {}
                self._algorithm_size = len(data)
        # A partial trailing line is read again after the recorder flushes it.
        with self.path.open('rb') as f:
            stat = os.fstat(f.fileno())
            if stat.st_ino != self.inode or stat.st_size < self.offset:
                raise ValueError('日志被替换或截断，请重新打开批次。')
            f.seek(self.offset)
            limit = self.offset + 1024*1024
            while f.tell() < limit:
                line = f.readline()
                if not line.endswith(b'\n'):
                    break
                # Skip raw sensor rows in older logs without parsing large arrays.
                if not line.startswith(RAW_PREFIXES):
                    event = json.loads(line)
                    if event['kind'] not in RAW_KINDS:
                        self._event(event)
                        self.events.append(event)
                self.offset = f.tell()
            return self.offset >= stat.st_size

    def _event(self, e):
        kind = e.get('kind')
        if kind not in ('attempt_begin', 'attempt_end', 'progress', 'failure', 'target_skipped'):
            return
        run = e.get('run_id', '')
        if self.run_id and self.run_id != run:
            raise ValueError('同一文件出现多个实验编号')
        self.run_id = run
        if kind == 'target_skipped':
            if e.get('status') == 'unreachable':
                self.skips.append(e)
            return
        if kind == 'progress':
            self.last_progress = e.get('stage', '')
        key = e.get('attempt_id')
        if not key:
            return
        if kind == 'attempt_begin':
            if key in self.attempts:
                raise ValueError('抓取尝试编号重复 ' + key)
            self.attempts[key] = dict(category=e['description'], instance=e.get('instance_id', ''),
                                      start=float(e['wall_stamp']), phase='', times={}, status='', failure='',
                                      failure_code='', failure_phase='', failure_time='')
            return
        if key not in self.attempts:
            return
        row = self.attempts[key]
        if kind == 'progress':
            phase = e['stage']
            if phase in MARKERS:
                t = float(e['wall_stamp'])
                if phase in row['times'] or not math.isfinite(t) or t < max(row['times'].values(), default=row['start']):
                    raise ValueError('阶段时间异常 ' + key)
                row['times'][phase] = t
            row['phase'] = phase
        elif kind == 'attempt_end':
            row['status'] = e['status']
        elif kind == 'failure':
            row['failure'] = e.get('description', '')
            row['failure_code'] = e.get('stage', '')
            row['failure_phase'] = row['phase']
            row['failure_time'] = e.get('wall_stamp', '')

    def failure_type(self, key):
        row = self.attempts[key]
        if row['failure_code'] == 'PLANNING_FAILED' and row['status'] in ('controller_failure','exception'):
            return 'planning_failed'
        # Physical outcomes require an observation. Failed commands alone do
        # not establish that the object was dropped or missed.
        _, grasp, placed = self.labels.get(key, EMPTY)
        if grasp == '0':
            return 'grasp_failed'
        if grasp == '1' and placed == '0':
            return 'placement_failed'
        return ''

    def failure_rows(self):
        for e in self.skips:
            yield (self.run_id, e['instance_id'], '', e['description'], 'unreachable',
                   FAILURE_NAMES['unreachable'], 'precheck', e['stage'], e.get('reason',''),
                   e['wall_stamp'], *(e.get(k,'') for k in ('frame_id','target_x','target_y','target_z')))
        for key, row in self.attempts.items():
            code = self.failure_type(key)
            if not code:
                continue
            planning = code == 'planning_failed'
            yield (self.run_id, row['instance'], key, row['category'], code, FAILURE_NAMES[code],
                   'planner' if planning else 'operator',
                   row['failure_phase'] if planning else ('GRASP' if code=='grasp_failed' else 'PLACE'),
                   row['failure'] if planning else '', row['failure_time'] if planning else row['start'],
                   '', '', '', '')

    def failure_counts(self):
        counts = Counter(self.failure_type(key) for key in self.attempts)
        counts['unreachable'] = len(self.skips)
        return {key:counts[key] for key in FAILURE_NAMES}

    def mark(self, key, column, value):
        if key not in self.attempts:
            raise ValueError('没有对应的抓取尝试')
        # A second window may be reviewing the same log. Never overwrite a stale row.
        with self.path.open('rb') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            saved = read_labels(self.label_path)
            old = self.labels.get(key, EMPTY)
            if saved.get(key, EMPTY) != old:
                self.labels = saved
                raise ValueError('此行已在其他窗口更新，请核对后重新选择。')
            values = list(old)
            values[column] = value
            saved[key] = tuple(values)
            validate(saved[key])
            write_table(self.label_path, FIELDS, ((k, *v) for k, v in saved.items()))
            self.labels = saved

    def save_compact(self, folder):
        """Create a separate snapshot. Do not replace a live stream or its labels."""
        stat = self.path.stat()
        if self.offset != stat.st_size or self.inode != stat.st_ino:
            raise ValueError('日志仍在更新或尚未读完，请稍后重试。')
        manifest = dict(self.manifest)
        if not manifest and self.path.with_name('manifest.json').exists():
            raise ValueError('启动配置尚未读完，无法保存副本。')
        manifest.update(record_mode='compact', source_events_bytes=self.offset)
        folder = Path(folder)
        folder.mkdir(exist_ok=False)
        for name in ('camera_info.json', 'algorithm_history.csv', 'attempt_reviews.csv'):
            src = self.path.with_name(name)
            if src.is_file():
                shutil.copyfile(src, folder/name)
        (folder/'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')
        with (folder/'events.jsonl').open('x', encoding='utf-8') as stream:
            for event in self.events:
                stream.write(json.dumps(event, ensure_ascii=False, separators=(',', ':'))+'\n')

    def export(self, folder):
        folder = Path(folder)
        folder.mkdir(exist_ok=False)
        write_table(folder/'key_events.csv', EVENT_FIELDS,
                    ([e.get(k, '') for k in EVENT_FIELDS] for e in self.events))
        write_table(folder/'failures.csv', FAILURE_FIELDS, self.failure_rows())
        write_table(folder/'failure_summary.csv', ('failure_type','failure_name','count'),
                    ((k, FAILURE_NAMES[k], n) for k,n in self.failure_counts().items()))
        write_table(folder/'attempt_annotations.csv', FIELDS,
                    ((k, *self.labels[k]) for k in self.attempts if '' not in self.labels.get(k, EMPTY)))
        fields = ('attempt_id', 'instance_id', 'predicted_class', 'start_wall', 'controller_status',
                  'last_phase', 'failure') + KEYS + tuple(m.lower()+'_s' for m in MARKERS[:-1]) + (
                  'failure_code','failure_type')
        write_table(folder/'attempts.csv', fields,
                    ((k, a['instance'], a['category'], a['start'], a['status'], a['phase'], a['failure'],
                      *self.labels.get(k, EMPTY), *durations(a), a['failure_code'], self.failure_type(k))
                     for k, a in self.attempts.items()))
