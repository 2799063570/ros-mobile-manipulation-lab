"""Operator review window. Reads local event files without calling ROS services."""
import sys
from datetime import datetime
from io import BytesIO
from pathlib import Path

from python_qt_binding.QtCore import QSocketNotifier, QTimer, Qt
from python_qt_binding.QtGui import QPixmap
from python_qt_binding.QtWidgets import (QAbstractItemView, QApplication, QComboBox, QFileDialog,
    QHBoxLayout, QHeaderView, QLabel, QMessageBox, QPushButton, QSizePolicy, QTableWidget, QTableWidgetItem,
    QTabWidget, QVBoxLayout, QWidget)

from .model import DETECTION_MODELS, PHASES
from .review_data import CLASSES, EMPTY, FAILURE_NAMES, ReviewLog, read_labels

CHOICES = (('类别正确', '类别错误'), ('抓取成功', '抓取失败'), ('正确落箱', '未正确落箱'))
PLOTS = ('各类抓取与落箱成功率', '六阶段耗时分布', '人工核对结果分布', '逐次结果矩阵', '不可达与失败原因统计')
ROOT = Path.home()/'aubo_experiments/sorting'
EVENT_NAMES = {'stage_begin':'阶段开始', 'stage_end':'阶段结束', 'progress':'任务进度',
               'target_skipped':'跳过目标', 'queue_remaining':'本轮有剩余',
               'attempt_begin':'开始尝试', 'attempt_end':'结束尝试', 'failure':'失败',
               'stop_reply':'停止响应', 'empty_confirmation':'空场确认', 'controller_result':'控制器返回'}
STAGES = {**PHASES, 'planning':'规划', 'execution':'执行', 'operation':'操作',
          'joint_motion':'关节运动', 'cartesian_motion':'笛卡尔运动', 'collision_audit':'碰撞复核',
          'scene_refresh':'场景刷新', 'pick_place':'抓放', 'gripper':'夹爪', 'perception_wait':'等待识别'}
STATUS = {'entered':'进入', 'running':'进行中', 'success':'完成', 'failure':'失败', 'exception':'异常',
          'unreachable':'不可达', 'partial':'未清空',
          'controller_success':'指令完成', 'controller_failure':'指令失败', 'confirmed':'已确认', 'timeout':'超时'}


def event_cells(event):
    stamp = event.get('wall_stamp', event.get('received_wall'))
    clock = datetime.fromtimestamp(stamp).strftime('%H:%M:%S.%f')[:-3] if stamp is not None else '—'
    kind, stage = event['kind'], event.get('stage', '')
    status = event.get('status', '')
    detail = event.get('description', '')
    if kind == 'target_skipped':
        detail = '#{} {} · 超出垂直抓取范围'.format(event.get('instance_id'), CLASSES.get(detail, detail))
    elif kind == 'queue_remaining':
        detail = '仅剩不可达目标'
    if kind == 'controller_result':
        stage = '轨迹'
        status = '指令完成' if event.get('action_status') == 3 and event.get('error_code') == 0 else '检查返回码'
        detail = '状态 {}  错误码 {}  {}'.format(event.get('action_status'), event.get('error_code'),
                                               event.get('error_string', ''))
    elapsed = event.get('elapsed_s')
    duration = f'{elapsed:.4g}' if elapsed is not None and (elapsed or kind == 'stage_end') else '—'
    return (clock, EVENT_NAMES.get(kind, kind), event.get('attempt_id', '').rsplit(':', 1)[-1] or '—',
            STAGES.get(stage, stage), STATUS.get(status, status), duration,
            PHASES.get(detail, CLASSES.get(detail, detail)))


class ReviewWindow(QWidget):
    def __init__(self, path=None):
        super().__init__()
        self.setWindowTitle('AUBO   /   分拣结果核对与绘图')
        self.resize(1090, 660)
        self.setStyleSheet('QWidget{font-size: 15px;color:#183953} QPushButton,QComboBox{padding:5px}'
                           'QHeaderView::section{background:#e5eef4;padding:6px;border:0}')
        self.log = None
        self.caught_up = False
        self.rows = {}
        self.signature = None
        self.pix = None
        layout = QVBoxLayout(self)
        top = QHBoxLayout()
        self.title = QLabel('选择本轮 events.jsonl')
        self.title.setTextFormat(Qt.PlainText)
        top.addWidget(self.title, 1)
        for name, callback in [('打开实验记录…', self.browse), ('导出统计 CSV…', self.export)]:
            b = QPushButton(name)
            b.clicked.connect(callback)
            top.addWidget(b)
        layout.addLayout(top)
        self.summary = QLabel()
        self.summary.setStyleSheet('background:#173d56;color:white;padding:12px; font-weight:bold')
        layout.addWidget(self.summary)
        self.failure_summary = QLabel()
        self.failure_summary.setStyleSheet('color:#923740; font-weight:bold')
        layout.addWidget(self.failure_summary)
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)
        page = QWidget()
        box = QVBoxLayout(page)
        guide = QLabel('按实际观察填写。物体被夹起并离开台面算抓取成功，释放后留在对应类别箱内算正确落箱。'
                       '看不清就保留“待确认”。每次选择自动保存，不会向机械臂发送指令。')
        guide.setWordWrap(True)
        box.addWidget(guide)
        self.progress = QLabel()
        self.progress.setTextFormat(Qt.PlainText)
        box.addWidget(self.progress)
        self.table = QTableWidget(0, 8)
        self.table.setHorizontalHeaderLabels(['尝试号', '时间', '目标 ID', '预测', '控制流程', '类别核对', '抓取结果', '放置结果'])
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setMinimumSectionSize(102)
        self.table.setAlternatingRowColors(True)
        box.addWidget(self.table, 1)
        self.tabs.addTab(page, '逐次核对')
        plots = QWidget()
        area = QVBoxLayout(plots)
        bar = QHBoxLayout()
        self.kind = QComboBox()
        self.kind.addItems(PLOTS)
        bar.addWidget(self.kind)
        draw = QPushButton('刷新图表')
        draw.clicked.connect(self.plot)
        bar.addWidget(draw)
        bar.addStretch()
        self.save_plot = QPushButton('保存图片…')
        self.save_plot.clicked.connect(self.save)
        bar.addWidget(self.save_plot)
        area.addLayout(bar)
        self.preview = QLabel()
        self.preview.setAlignment(Qt.AlignCenter)
        self.preview.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        area.addWidget(self.preview, 1)
        self.tabs.addTab(plots, '实验绘图')
        history = QWidget()
        events = QVBoxLayout(history)
        controls = QHBoxLayout()
        self.info = QLabel()
        self.info.setTextFormat(Qt.PlainText)
        self.info.setWordWrap(True)
        controls.addWidget(self.info, 1)
        self.copy_button = QPushButton('另存精简副本…')
        self.copy_button.clicked.connect(self.copy_log)
        self.copy_button.setEnabled(False)
        controls.addWidget(self.copy_button)
        events.addLayout(controls)
        self.history = QTableWidget(0, 7)
        self.history.setHorizontalHeaderLabels(['时间', '事件', '尝试号', '阶段', '状态', '耗时 / s', '说明'])
        self.history.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.history.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.history.verticalHeader().hide()
        self.history.horizontalHeader().setStretchLastSection(True)
        for i, width in enumerate((130, 120, 76, 155, 110, 106)):
            self.history.setColumnWidth(i, width)
        self.history.setAlternatingRowColors(True)
        events.addWidget(self.history)
        self.tabs.addTab(history, '运行记录')
        self.tabs.currentChanged.connect(self.plot)
        self.kind.currentIndexChanged.connect(self.plot)
        self.status = QLabel('等待选择实验记录')
        self.status.setTextFormat(Qt.PlainText)
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        if path:
            self.open_log(path)

    def browse(self):
        name, _ = QFileDialog.getOpenFileName(self, '选择实验事件', str(ROOT), '实验事件 (events.jsonl)')
        if name:
            self.open_log(name)

    def open_log(self, path):
        try:
            log = ReviewLog(path)
        except (ValueError, OSError) as exc:
            self.status.setText(str(exc))
            return
        self.log = log
        self.signature = None
        self.rows.clear()
        self.table.setRowCount(0)
        self.history.setRowCount(0)
        self.tabs.setCurrentIndex(0)
        self.title.setText(str(log.path.parent))
        self.status.setText('核对结果自动保存到本批 attempt_reviews.csv')
        self.timer.start(600)
        self.refresh()
        if not log.attempts:
            self.tabs.setCurrentIndex(2)

    def refresh(self):
        if not self.log:
            return
        log = self.log
        try:
            self.caught_up = caught_up = log.poll()
            self.timer.setInterval(600 if caught_up else 100)
            self.copy_button.setEnabled(caught_up and bool(log.events))
            self.update_history(caught_up)
            labels = read_labels(log.label_path)
            log.labels = labels
            self.progress.setText('最新进度    ' + PHASES.get(log.last_progress, log.last_progress or '等待事件') +
                                  ('    ·    还没有抓取尝试' if not log.attempts else '') +
                                  ('' if caught_up else '    ·    正在读取历史记录'))
            signature = (log.offset if not caught_up else None, len(log.skips), tuple(labels.items()),
                         tuple((k, a['phase'], a['status'], a['failure']) for k,a in log.attempts.items()))
            if signature == self.signature:
                return
            self.signature = signature
            self.sync()
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as exc:
            self.timer.stop()
            self.caught_up = False
            self.copy_button.setEnabled(False)
            self.table.setEnabled(False)
            self.status.setText('读取中断，请重新打开记录。' + str(exc))

    def update_history(self, caught_up):
        log = self.log
        mode = {'compact':'精简记录', 'full':'完整记录'}.get(log.manifest.get('record_mode'), '旧版或未标注模式')
        state = PHASES.get(log.last_progress, log.last_progress or '等待事件')
        info = [mode, f'{len(log.events)} 条关键事件', state if caught_up else '正在读取历史记录']
        params = log.algorithm
        if params:
            model = params.get('detection_model', '')
            info.extend(['最近参数', DETECTION_MODELS.get(model, model), params.get('planner_id', ''),
                         '速度 ' + params.get('velocity_scaling', ''), '加速度 ' + params.get('acceleration_scaling', '')])
        self.info.setText('   ·   '.join(info))
        table = self.history
        first = table.rowCount()
        if first == len(log.events):
            return
        scroll = table.verticalScrollBar()
        follow = scroll.value() == scroll.maximum()
        table.setRowCount(len(log.events))
        for row in range(first, len(log.events)):
            for col, value in enumerate(event_cells(log.events[row])):
                cell = QTableWidgetItem(value)
                cell.setToolTip(value)
                table.setItem(row, col, cell)
        if follow:
            table.scrollToBottom()

    def sync(self):
        self.table.setEnabled(True)
        scroll = self.table.verticalScrollBar()
        follow = scroll.value() == scroll.maximum()
        new_attempt = len(self.rows) != len(self.log.attempts)
        totals = []
        for key, a in self.log.attempts.items():
            values = self.log.labels.get(key, EMPTY)
            totals.append(values)
            if key not in self.rows:
                row = self.table.rowCount()
                self.table.insertRow(row)
                self.rows[key] = row
                self.table.setRowHeight(row, 43)
                texts = (key.rsplit(':', 1)[-1], datetime.fromtimestamp(a['start']).strftime('%H:%M:%S'),
                         str(a['instance'] or '—'), CLASSES.get(a['category'], a['category']), '')
                for col, text in enumerate(texts):
                    item = QTableWidgetItem(text)
                    item.setTextAlignment(Qt.AlignCenter)
                    item.setToolTip(key)
                    self.table.setItem(row, col, item)
                for j, options in enumerate(CHOICES):
                    combo = QComboBox()
                    combo.addItem('待确认', '')
                    combo.addItem(options[0], '1')
                    combo.addItem(options[1], '0')
                    combo.activated.connect(lambda _, k=key, c=j, b=combo: self.mark(k, c, b.currentData()))
                    self.table.setCellWidget(row, j+5, combo)
            row = self.rows[key]
            state = {'controller_success':'指令完成', 'controller_failure':'指令失败', 'exception':'异常'}
            item = self.table.item(row, 4)
            item.setText(state.get(a['status'], PHASES.get(a['phase'], a['phase'] or '已开始')))
            if self.log.failure_type(key) == 'planning_failed':
                item.setText('规划失败')
            item.setToolTip(a['failure'] or key)
            for col, value in enumerate(values, 5):
                combo = self.table.cellWidget(row, col)
                combo.setCurrentIndex(combo.findData(value))
                combo.setStyleSheet('QComboBox{color:%s}' % {'':'#5B6E7B', '1':'#00705C', '0':'#AC441E'}[value])
        if follow and new_attempt:
            self.table.scrollToBottom()
        count = len(totals)
        self.failure_summary.setText('      '.join(
            f'{FAILURE_NAMES[k]}  {n}' for k,n in self.log.failure_counts().items()) +
            '      ·      不可达按跳过的目标计，抓取与放置失败按人工核对计')
        known = sum('' not in v for v in totals)
        good = totals.count(('1','1','1'))
        def ratio(hits, n):
            return f'{hits}/{n}' if n else '—'
        def rate(col):
            return ratio(sum(v[col]=='1' for v in totals), sum(bool(v[col]) for v in totals))
        self.summary.setText(f'抓取尝试  {count} 次       抓取成功  {rate(1)}       正确落箱  {rate(2)}'
                             f'       三项通过  {ratio(good,known)}       待核对  {count-known} 次     （分母为已核对次数）')
        self.plot()

    def mark(self, key, column, value):
        try:
            self.log.mark(key, column, value)
            self.status.setText(f'已保存 {key}    ·    attempt_reviews.csv')
        except (OSError, ValueError) as exc:
            self.status.setText('本次未保存。' + str(exc))
        self.sync()

    def copy_log(self):
        folder = QFileDialog.getExistingDirectory(self, '选择副本存放目录，将新建子目录', str(ROOT))
        if not folder:
            return
        try:
            path = Path(folder)/datetime.now().strftime('compact_%Y%m%d_%H%M%S_%f')
            self.log.save_compact(path)
            self.status.setText('已另存当前快照，后续核对仍写入原批次。副本位于 ' + str(path))
        except (OSError, ValueError) as exc:
            self.status.setText(str(exc))

    def export(self):
        if not self.log or not self.log.events:
            self.status.setText('还没有关键事件可导出。')
            return
        if not self.caught_up:
            self.status.setText('记录尚未读完，请等待读取完成。')
            return
        folder = QFileDialog.getExistingDirectory(self, '选择导出位置，将新建子目录', str(self.log.path.parent))
        if not folder:
            return
        try:
            path = Path(folder)/datetime.now().strftime('review_%Y%m%d_%H%M%S_%f')
            self.log.export(path)
            self.status.setText('已导出关键事件、逐次过程、失败明细及汇总和完整标注到 ' + str(path))
        except (OSError, ValueError) as exc:
            self.status.setText(str(exc))

    def plot(self, *_):
        if self.tabs.currentIndex() != 1:
            return
        self.save_plot.setEnabled(False)
        self.pix = None
        self.preview.clear()
        if not self.log or (not self.log.attempts and not (self.kind.currentIndex()==4 and self.log.skips)):
            self.preview.setText('等待抓取尝试，或打开历史实验记录。')
            return
        try:
            from .review_plots import render
            buf = BytesIO()
            render(self.log, self.kind.currentIndex(), buf)
            self.pix = QPixmap()
            if not self.pix.loadFromData(buf.getvalue()):
                raise ValueError('预览生成失败')
            self.scale_preview()
            self.save_plot.setEnabled(True)
        except Exception as exc:
            self.preview.setText(str(exc))

    def scale_preview(self):
        if self.pix is not None:
            self.preview.setPixmap(self.pix.scaled(self.preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.scale_preview()

    def save(self):
        from .review_plots import render
        from tempfile import TemporaryDirectory
        formats = {'PNG (*.png)': 'png', 'PDF (*.pdf)': 'pdf'}
        path, selected = QFileDialog.getSaveFileName(self, '保存图表', str(self.log.path.parent/self.kind.currentText()),
                                                    ';;'.join(formats))
        if not path:
            return
        target = Path(path)
        if not target.suffix:
            target = target.with_suffix('.' + formats.get(selected, 'png'))
            if target.exists() and QMessageBox.question(
                    self, '覆盖图片', f'是否覆盖 {target.name}？', QMessageBox.Yes | QMessageBox.No,
                    QMessageBox.No) != QMessageBox.Yes:
                return
        fmt = target.suffix[1:].lower()
        if fmt not in formats.values():
            self.status.setText('请选择 PNG 或 PDF 格式。')
            return
        try:
            with TemporaryDirectory(dir=target.parent) as tmp:
                output = Path(tmp)/target.name
                render(self.log, self.kind.currentIndex(), output, fmt, 600)
                output.replace(target)
            self.status.setText('图表已保存到 ' + str(target))
        except Exception as exc:
            self.status.setText(str(exc))


if __name__ == '__main__':
    app = QApplication(sys.argv[:1])
    if '--follow-panel' in sys.argv[2:]:
        # The panel owns the only writer. EOF also covers a panel crash.
        panel = QSocketNotifier(sys.stdin.fileno(), QSocketNotifier.Read)
        panel.activated.connect(app.quit)
    path = sys.argv[1] if len(sys.argv)>1 else max(ROOT.glob('*/jsonl/events.jsonl'),
                                                   key=lambda p: p.stat().st_mtime_ns, default=None)
    window = ReviewWindow(None if path == '--browse' else path)
    window.show()
    if path == '--browse':
        QTimer.singleShot(0, window.browse)
    sys.exit(app.exec_())
