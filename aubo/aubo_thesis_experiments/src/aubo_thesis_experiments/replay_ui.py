"""AUBO trial browser and Table 8 review. ROS imports are confined to live mode."""
import sys
from pathlib import Path
from threading import Thread

try:
    from python_qt_binding import QtCore as C, QtGui as G, QtWidgets as W
    Signal = C.Signal
except ImportError:
    from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
    Signal = C.pyqtSignal

from .paired_joints import JOINTS, read_json
from .replay import digest, read_samples
from .replay_review import (SOURCES, FORMULAS, append_note, compare, create_batch, notes,
                            rebuild, render_trace, rows, run_folder, schedule_for, trace_file,
                            trial_state, unique_name)

METHOD = {'nsg': 'NSG', 'rrt_connect': 'RRT-Connect'}
AXES = dict(zip((*JOINTS, 'all_joints'), ('J1 肩', 'J2 上臂', 'J3 前臂', 'J4 腕 1',
                                            'J5 腕 2', 'J6 腕 3', '六轴合计')))
STYLE = """
QWidget {color:#20354a; font-size:13px;}
QMainWindow, QWidget#body {background:#f1f5f8;}
QFrame#bar {background:#153651; border-radius:7px;}
QLabel#title {color:white; font-size:19px; font-weight:600;}
QLabel#badge {color:#88e3d5; font-size:13px;}
QLabel#muted {color:#546e80;}
QLabel#summary {color:#135671; background:#e1eff4; padding:9px; border-radius:5px; font-weight:600;}
QLabel#formula {background:white; border:1px solid #d9e4ea; border-left:4px solid #157678;
 padding:10px; border-radius:4px;}
QPushButton {padding:6px 12px; background:#fff; border:1px solid #c6d5df; border-radius:5px;}
QPushButton:hover {background:#e7f4f4; border-color:#118485;}
QPushButton#primary {background:#116b70; color:white; border:1px solid #116b70; font-weight:600;}
QPushButton#danger {color:white; background:#b73737; border:1px solid #b73737;}
QPushButton:disabled, QPushButton#danger:disabled, QPushButton#primary:disabled
 {background:#edf1f4; color:#899dac; border:1px solid #dde5ea;}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {background:white; padding:4px; border:1px solid #c4d4df; border-radius:4px;}
QTableWidget, QTextEdit, QPlainTextEdit {background:#fff; alternate-background-color:#f5f8fa;
 border:1px solid #d5e0e6;selection-background-color:#c7e8e7;selection-color:#15494b;}
QHeaderView::section {background:#e3ecf2;color:#334e63;font-weight:600;padding:7px;border:0px;}
QTabWidget::pane {background:#f8fafc;border:1px solid #d7e3ea;}
QTabBar::tab {padding:10px 20px;color:#546879;}
QTabBar::tab:selected {color:#126b70; font-weight:600; background:#fff; border-bottom:3px solid #12787b;}
"""


def label(text='', style=''):
    value = W.QLabel(text)
    value.setTextFormat(C.Qt.PlainText)
    value.setObjectName(style)
    return value


def btn(text, slot, kind=''):
    button = W.QPushButton(text)
    button.setObjectName(kind)
    button.clicked.connect(slot)
    return button


def row(layout, *controls):
    container = W.QHBoxLayout()
    for item in controls:
        if item is None:
            container.addStretch()
        elif isinstance(item, str):
            container.addWidget(label(item))
        else:
            container.addWidget(item)
    layout.addLayout(container)


def table(names):
    widget = W.QTableWidget(0, len(names))
    widget.setHorizontalHeaderLabels(names)
    widget.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
    widget.setSelectionBehavior(W.QAbstractItemView.SelectRows)
    widget.setSelectionMode(W.QAbstractItemView.SingleSelection)
    widget.setAlternatingRowColors(True)
    widget.verticalHeader().hide()
    widget.verticalHeader().setDefaultSectionSize(30)
    widget.setShowGrid(False)
    widget.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
    return widget


def fill(widget, data):
    widget.setRowCount(0)
    widget.setRowCount(len(data))
    for i, record in enumerate(data):
        for j, value in enumerate(record):
            text = '—' if value is None else str(value)
            cell = W.QTableWidgetItem(text)
            cell.setToolTip(text)
            if text in ('执行流程失败', '状态异常', '排除', '记录不全'):
                cell.setForeground(G.QColor('#b73737'))
            if text in ('执行流程成功', '可用', '已配对'):
                cell.setForeground(G.QColor('#087365'))
            widget.setItem(i, j, cell)


def open_file(path):
    if not path.exists() or not G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(path))):
        raise ValueError('无法打开 ' + str(path))


class ReviewWindow(W.QMainWindow):
    finished = Signal(object, object, str)

    def __init__(self, home, motion=None):
        super().__init__()
        self.home, self.motion = home, motion
        self.root = self.report = self.trace = self.picture = None
        self.summary, self.trials, self.plan, self.ledger = [], [], [], []
        self.busy = False
        self.setWindowTitle('AUBO i5 · 关节回放与误差复核')
        self.resize(1250, 870)
        self.setStyleSheet(STYLE)
        body = W.QWidget()
        body.setObjectName('body')
        self.setCentralWidget(body)
        panel = W.QVBoxLayout(body)
        panel.setSpacing(9)
        bar = W.QFrame()
        bar.setObjectName('bar')
        top = W.QHBoxLayout(bar)
        top.addWidget(label('  AUBO i5    /    轨迹回放与误差复核', 'title'))
        top.addStretch()
        top.addWidget(label('ROS  ·  逐次确认执行  ' if motion else '离线分析  ·  未连接机械臂  ', 'badge'))
        panel.addWidget(bar)
        self.folder = label('请新建批次，或选择包含 schedule.csv 的记录目录', 'muted')
        self.folder.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        self.folder.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Preferred)
        self.bar = W.QWidget()
        actions = W.QHBoxLayout(self.bar)
        actions.setContentsMargins(0,0,0,0)
        actions.addWidget(self.folder, 1)
        self.source = W.QComboBox()
        for key in ('pilot', 'new', 'historical'):
            self.source.addItem(SOURCES[key], key)
        self.source.currentIndexChanged.connect(self.forget_report)
        self.audit_button = btn('复算并导出', self.audit, 'primary')
        self.csv = W.QCheckBox('允许仅 CSV')
        self.csv.setToolTip('缺少原始日志时允许使用同一 E5 试次的反馈 CSV。仍需完整状态。')
        self.csv.toggled.connect(self.forget_report)
        self.show_report = btn('报告目录', lambda: self.guard(lambda: open_file(self.report)))
        for widget in (btn('新建批次', self.new_batch), btn('打开批次', self.choose_batch),
                       self.source, self.csv, self.audit_button, self.show_report):
            actions.addWidget(widget)
        panel.addWidget(self.bar)
        self.tabs = W.QTabWidget()
        panel.addWidget(self.tabs, 1)
        self.trial_page()
        if motion:
            self.tabs.addTab(motion, '起终点与执行')
            motion.state_changed.connect(self.lock_motion)
            motion.record_changed.connect(self.after_motion)
        self.formula_page()
        self.chart_page()
        self.message = label('原始数据在批次目录中保留。每次复算都会创建独立报告。', 'muted')
        self.message.setWordWrap(True)
        self.message.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        panel.addWidget(self.message)
        self.finished.connect(self.finish)
        self.forget_report()
        self.refresh()

    def page(self, title):
        widget = W.QWidget()
        self.tabs.addTab(widget, title)
        layout = W.QVBoxLayout(widget)
        layout.setSpacing(9)
        return layout

    def trial_page(self):
        page = self.page('试次与记录')
        self.count = label('', 'summary')
        page.addWidget(self.count)
        self.grid = table(('场景', '分组', '重复', '规划器', '运行编号', '执行记录', '误差复核', '采样数', '备注'))
        self.grid.currentCellChanged.connect(self.chosen)
        page.addWidget(self.grid, 1)
        self.detail = W.QPlainTextEdit()
        self.detail.setReadOnly(True)
        self.detail.setMaximumHeight(92)
        self.detail.setPlaceholderText('选择试次查看原始状态、失败原因和现场备注。')
        page.addWidget(self.detail)
        self.note = btn('追加原因与佐证', lambda: self.annotate(False))
        self.raw = btn('查看指令与反馈', self.load_trace)
        self.run_button = btn('载入所选试次', self.load_motion, 'primary')
        self.run_button.setVisible(self.motion is not None)
        self.open_trial = btn('原始目录', lambda: self.guard(lambda: open_file(run_folder(self.root, self.item()))))
        row(page, btn('刷新记录', self.reload), self.open_trial, self.note, self.raw, None, self.run_button)

    def formula_page(self):
        page = self.page('表 8 与计算依据')
        info = label(FORMULAS, 'formula')
        info.setWordWrap(True)
        page.addWidget(info)
        self.scope = W.QComboBox()
        self.scope.addItem('各方法全部可用试次', 'all_usable')
        self.scope.addItem('仅双方可用的配对试次', 'paired')
        self.scope.currentIndexChanged.connect(self.compare_table)
        self.scope_text = label('', 'muted')
        self.evidence = btn('记录原算法与证据', lambda: self.annotate(True))
        row(page, self.scope, self.scope_text, None, self.evidence)
        self.comparison = table(('方法', '关节', '原 RMSE', '原 MaxAE', '原峰值/√2', '复算 RMSE',
                                 '复算 MaxAE', 'Δ RMSE', 'Δ MaxAE', '试次'))
        self.comparison.verticalHeader().setMinimumSectionSize(22)
        self.comparison.verticalHeader().setDefaultSectionSize(24)
        page.addWidget(self.comparison, 1)
        self.history = W.QPlainTextEdit()
        self.history.setReadOnly(True)
        self.history.setMaximumHeight(66)
        page.addWidget(self.history)

    def chart_page(self):
        page = self.page('误差可视化')
        self.charts = W.QComboBox()
        self.charts.setMinimumWidth(220)
        for title in ('所选试次 · 指令与反馈', '所选试次 · 六轴误差', '批次 · 逐次 RMSE 分布',
                      '批次 · 首对有效六轴误差', '批次 · 执行与缺失统计'):
            self.charts.addItem(title)
        self.charts.currentIndexChanged.connect(self.draw)
        self.caption = label('', 'muted')
        self.caption.setWordWrap(True)
        self.caption.setMinimumWidth(280)
        self.export_graph = btn('打开图件目录', lambda: self.guard(lambda: open_file(self.picture.parent)))
        row(page, self.charts, self.caption, None, self.export_graph)
        self.image = label()
        self.image.installEventFilter(self)
        self.image.setAlignment(C.Qt.AlignCenter)
        self.image.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Ignored)
        page.addWidget(self.image, 1)
        self.samples = table(('角度 / rad', 'J1', 'J2', 'J3', 'J4', 'J5', 'J6'))
        self.samples.setMaximumHeight(135)
        self.slider = W.QSlider(C.Qt.Horizontal)
        self.slider.valueChanged.connect(self.at_sample)
        self.stamp = label('', 'muted')
        page.addWidget(self.samples)
        page.addWidget(self.slider)
        page.addWidget(self.stamp)
        self.tabs.currentChanged.connect(self.tab_change)

    def guard(self, callback):
        try:
            callback()
        except Exception as exc:
            self.message.setText('操作未完成  ·  ' + str(exc))
            W.QMessageBox.warning(self, '核对记录', str(exc))

    def start(self, task, callback, title):
        if self.busy or (self.motion and self.motion.busy):
            return
        self.busy = True
        self.message.setText(title)
        self.bar.setEnabled(False)
        self.tabs.setEnabled(False)
        def work():
            try:
                value = task()
            except Exception as exc:
                self.finished.emit(callback, None, str(exc))
            else:
                self.finished.emit(callback, value, '')
        Thread(target=work, daemon=True).start()

    def finish(self, callback, result, error):
        self.busy = False
        self.bar.setEnabled(True)
        self.tabs.setEnabled(True)
        if error:
            self.message.setText(error)
            W.QMessageBox.warning(self, '处理失败', error)
        else:
            self.guard(lambda: callback(result))

    def new_batch(self):
        dialog = W.QDialog(self)
        dialog.setWindowTitle('新建配对批次')
        layout = W.QFormLayout(dialog)
        target = W.QLineEdit(str(self.home / unique_name('E5')))
        target.setMinimumWidth(410)
        layout.addRow('新目录', target)
        fields = []
        for title, initial, minimum in [('简单场景', 5, 0), ('困难场景', 5, 0), ('每方法重复', 3, 1), ('顺序种子', 42, 0)]:
            field = W.QSpinBox()
            field.setRange(minimum, 9999 if len(fields)==3 else 100)
            field.setValue(initial)
            fields.append(field)
            layout.addRow(title, field)
        layout.addRow(label('每个场景使用同一对路径。新建清单不会触发运动。'))
        ok = W.QDialogButtonBox(W.QDialogButtonBox.Ok | W.QDialogButtonBox.Cancel)
        ok.accepted.connect(dialog.accept)
        ok.rejected.connect(dialog.reject)
        layout.addRow(ok)
        if dialog.exec_():
            def create():
                root = Path(target.text()).expanduser().resolve()
                create_batch(root, *(v.value() for v in fields))
                self.load_batch(root)
            self.guard(create)

    def choose_batch(self):
        name = W.QFileDialog.getExistingDirectory(self, '选择含 schedule.csv 的批次', str(self.home))
        if name:
            self.guard(lambda: self.load_batch(Path(name)))

    def load_batch(self, root):
        root = root.resolve()
        plan = schedule_for(root)
        ledger = notes(root)
        if self.motion:
            self.motion.reset_trial()
        self.root, self.plan, self.ledger = root, plan, ledger
        self.schedule_hash = digest(root/'schedule.csv')
        self.folder.setText(str(root))
        self.folder.setToolTip(str(root))
        self.source.setCurrentIndex(0)
        self.csv.setChecked(False)
        self.tabs.setCurrentIndex(0)
        self.forget_report()
        self.refresh(0)
        self.message.setText('已载入清单。请选择实际数据来源后复算，未确认时保留调试标记。')

    def reload(self):
        if self.root:
            self.guard(lambda: self.load_batch(self.root))

    def item(self):
        i = self.grid.currentRow()
        return self.plan[i] if 0 <= i < len(self.plan) else None

    def forget_report(self, *_):
        self.report, self.summary, self.trials = None, [], []
        self.show_report.setEnabled(False)
        self.audit_button.setEnabled(bool(self.root))
        self.evidence.setEnabled(bool(self.root))
        if hasattr(self, 'charts'):
            self.clear_trace()
        self.compare_table()
        if self.plan:
            self.refresh()

    def refresh(self, index=None):
        if index is None:
            index = max(0, self.grid.currentRow())
        self.states = [trial_state(self.root, r) for r in self.plan]
        entries = []
        for i, item in enumerate(self.plan):
            t = self.trials[i] if self.trials else {}
            checked = ('已配对' if t.get('paired')=='True' else '可用' if t.get('usable')=='True'
                       else '缺失' if t.get('outcome')=='missing' else '排除' if t else '—')
            entries.append((item['pair_id'], item['stratum'], item['repeat'], METHOD[item['method']],
                            item['run_id'], self.states[i][0], checked, t.get('samples'),
                            sum(n['trial']==item for n in self.ledger) or '—'))
        self.grid.blockSignals(True)
        fill(self.grid, entries)
        if entries:
            self.grid.setCurrentCell(index, 0)
        self.grid.blockSignals(False)
        states = [s[0] for s in self.states]
        total = len(states)
        pending = states.count('待执行')
        ok, failed = states.count('执行流程成功'), states.count('执行流程失败')
        self.count.setText(f'计划  {total}     /     待执行  {pending}     /     流程成功  {ok}     /     '
                           f'流程失败  {failed}     /     记录异常  {total-pending-ok-failed}     /     '
                           + (f"可用  {sum(t['usable']=='True' for t in self.trials)}" if self.trials else '待复核'))
        self.chosen()
        self.compare_table()

    def chosen(self, *_):
        self.clear_trace()
        item = self.item()
        if self.motion and self.motion.trial and item != self.motion.trial:
            self.motion.reset_trial()
        for b in (self.note, self.run_button):
            b.setEnabled(bool(item))
        folder = run_folder(self.root, item) if item else None
        self.open_trial.setEnabled(bool(folder and folder.exists()))
        self.raw.setEnabled(bool(folder and any((folder/f).is_file() for f in ('controller.jsonl','feedback.csv'))))
        self.detail.clear()
        if item:
            i = self.grid.currentRow()
            t = self.trials[i] if self.trials else {}
            text = [str(folder), self.states[i][1], t.get('reason'), t.get('controller_text')]
            text.extend(n['at'] + '  ' + n['note'] for n in self.ledger if n['trial']==item)
            self.detail.setPlainText('\n'.join(dict.fromkeys(x for x in text if x)))

    def compare_table(self, *_):
        data = compare(self.summary, self.source.currentData(), self.scope.currentData())
        def number(x):
            return '—' if x is None else f'{x:.6f}'
        fill(self.comparison, [(METHOD[d['method']], AXES[d['joint']], f"{d['old_rmse']:.4f}",
                               f"{d['old_max']:.4f}", *(number(d[k]) for k in (
                                   'candidate_max_div_sqrt2','new_rmse','new_max','delta_rmse','delta_max')),
                               d['runs']) for d in data])
        self.scope_text.setText('单位 rad   ·   ' + self.source.currentText() +
                                ('   ·   已复核' if self.report else '   ·   等待复算'))
        self.history.setPlainText('\n'.join(n['at']+'   '+n['note'] for n in self.ledger if n['trial'] is None)
                                  or '历史计算过程尚未证实。请记录原工作表、公式或脚本位置和核查结论。')

    def annotate(self, general):
        item = None if general else self.item()
        prompt = ('原计算步骤、证据文件与位置、核查结论。没有原始证据时注明待确认。' if general else
                  '现场观察、控制器报错、录像时间或证据路径。不能确认原因时填未知。')
        text, ok = W.QInputDialog.getMultiLineText(self, '追加记录 · 保留原数据', prompt)
        if ok:
            def save():
                append_note(self.root, item, text)
                self.ledger = notes(self.root)
                self.forget_report()
                self.message.setText('备注已追加。重新复算即可导出带备注的报告。')
            self.guard(save)

    def audit(self):
        source, allow = self.source.currentData(), self.csv.isChecked()
        root = self.root
        def compute():
            if digest(root/'schedule.csv') != self.schedule_hash:
                raise ValueError('任务清单已更改，请刷新后重试')
            return rebuild(root, source, allow)
        def done(path):
            self.report = path
            self.summary = rows(path/'table8.csv')
            self.trials = rows(path/'trials.csv')
            self.show_report.setEnabled(True)
            self.refresh()
            extra = read_json(path/'audit.json')['unscheduled_directories']
            self.message.setText(f'清单外目录 {len(extra)} 个  ·  报告已保存至 {path}')
            if not self.summary:
                self.message.setText('未找到可入表的反馈。请核对试次记录。报告已保存至 ' + str(path))
            self.tabs.setCurrentIndex(self.tabs.count()-2 if self.summary else 0)
        self.forget_report()
        self.start(compute, done, '校验控制器目标、时间和样本，正在汇总各关节误差…')

    def clear_trace(self):
        self.trace = self.picture = None
        self.image.clear()
        self.caption.clear()
        self.stamp.clear()
        self.samples.setVisible(False)
        self.slider.setVisible(False)
        self.export_graph.setEnabled(False)

    def tab_change(self, *_):
        if self.tabs.currentIndex() == self.tabs.count()-1:
            self.draw()

    def load_trace(self):
        self.charts.blockSignals(True)
        self.charts.setCurrentIndex(0)
        self.charts.blockSignals(False)
        self.tabs.setCurrentIndex(self.tabs.count()-1)

    def draw(self, *_):
        choice = self.charts.currentIndex()
        self.clear_trace()
        if choice >= 2:
            filename, title = [('run_rmse.png', '每点为一次有效执行'),
                               ('joint_errors.png', '按清单顺序选择第一对均可用的试次'),
                               ('outcomes.png', '按执行流程状态归类。失败包含下发前拒绝，原因见试次记录。')][choice-2]
            path = self.report / filename if self.report else None
            if path and path.is_file():
                self.view(path)
                self.caption.setText(title)
            else:
                self.image.setText('请先复算。分布图至少需要一个可用试次，对比图需要一对有效记录。')
            return
        item = self.item()
        if not item or not self.raw.isEnabled():
            self.image.setText('在「试次与记录」选择已采集的试次，再查看关节反馈。')
            return
        root = self.root
        title = ' / '.join((item['pair_id'], METHOD[item['method']], item['run_id']))
        def plot():
            path, note = trace_file(root, item)
            target = root / '_reports' / unique_name('plot')
            return render_trace(path, target, title, choice==1), read_samples(path), note
        def show(result):
            file, self.trace, note = result
            self.view(file)
            self.caption.setText(title)
            self.message.setText(note)
            self.slider.setRange(0, len(self.trace)-1)
            self.slider.setValue(0)
            self.samples.show()
            self.slider.show()
            self.at_sample(0)
        self.start(plot, show, '按控制器时间顺序读取六轴反馈…')

    def view(self, path):
        self.picture = path
        self.export_graph.setEnabled(True)
        self.scale_image()

    def scale_image(self):
        if self.picture:
            self.image.setPixmap(G.QPixmap(str(self.picture)).scaled(
                self.image.size(), C.Qt.KeepAspectRatio, C.Qt.SmoothTransformation))

    def eventFilter(self, watched, event):
        if event.type() == C.QEvent.Resize and watched is self.image and self.picture:
            C.QTimer.singleShot(0, self.scale_image)
        return super().eventFilter(watched, event)

    def at_sample(self, i):
        if not self.trace:
            return
        t, stamp, *values = self.trace[i]
        self.stamp.setText(f'样本 {i+1} / {len(self.trace)}     ·     {t:.6f} s     ·     原始时间戳 {stamp} ns     ·     角度 rad')
        command, feedback = values[:6], values[6:]
        fill(self.samples, [(name, *(f'{v:.6f}' for v in values)) for name, values in
                            [('期望',command), ('实测',feedback), ('误差',[a-b for a,b in zip(feedback,command)])]])

    def load_motion(self):
        def load():
            self.motion.bind(self.root, self.item(), self.schedule_hash)
            self.tabs.setCurrentWidget(self.motion)
        self.guard(load)

    def lock_motion(self, active):
        self.bar.setEnabled(not active)
        for i in range(self.tabs.count()):
            if self.tabs.widget(i) is not self.motion:
                self.tabs.setTabEnabled(i, not active)

    def after_motion(self):
        self.guard(lambda: setattr(self, 'ledger', notes(self.root)))
        self.forget_report()
        self.message.setText('请查看操作状态及试次记录，采集完成后重新复算。')

    def closeEvent(self, event):
        if self.busy or (self.motion and self.motion.busy):
            self.message.setText('任务仍在进行。执行中请通过「请求停止执行」操作，等待状态返回。')
            event.ignore()
        else:
            event.accept()
