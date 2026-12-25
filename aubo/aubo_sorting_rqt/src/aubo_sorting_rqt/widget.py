"""Qt presentation, independent of ROS IO so it can be exercised offline."""
import datetime
import math
import time

from python_qt_binding.QtCore import Qt, Signal, QRectF
from python_qt_binding.QtGui import QColor, QPainter, QPen
from python_qt_binding.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QGridLayout,
    QGroupBox, QHBoxLayout, QHeaderView, QLabel, QPlainTextEdit, QPushButton,
    QScrollArea, QSpinBox, QSplitter, QTableWidget, QTableWidgetItem, QTabWidget,
    QVBoxLayout, QWidget,
)

from .model import ACTIONS, IDLE_STATES, PARAMETERS, PLANNER_PARAMETERS, PHASES, QUEUE_STATES, STATES, available_actions, process_step, state_code
from .model import DETECTION_MODELS
from aubo_perception.camera_profile import PROFILES, read_profile, save_profile

COLORS = {'bottle': '#059669', 'can': '#0284c7', 'box': '#b45309'}


class CameraView(QWidget):
    def __init__(self):
        super(CameraView, self).__init__()
        self.image = None
        self.setMinimumSize(260, 190)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor('#172b3a'))
        if self.image is None:
            painter.setPen(QColor('#b6c8d4'))
            painter.drawText(self.rect(), Qt.AlignCenter, '等待相机画面')
        else:
            size = self.image.size().scaled(self.size(), Qt.KeepAspectRatio)
            target = QRectF((self.width()-size.width())/2, (self.height()-size.height())/2,
                            size.width(), size.height())
            painter.drawImage(target, self.image)


class QueueMap(QWidget):
    def __init__(self):
        super(QueueMap, self).__init__()
        self.rows = []
        self.cell = {}
        self.setMinimumSize(260, 190)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor('#f7fafc'))
        bounds = QRectF(42, 16, max(1, self.width()-65), max(1, self.height()-54))
        center, size = self.cell.get('table_center'), self.cell.get('table_size')
        if center and size:
            xmin, xmax = center[0]-size[0]/2, center[0]+size[0]/2
            ymin, ymax = center[1]-size[1]/2, center[1]+size[1]/2
        else:
            xmin, xmax, ymin, ymax = -.5, .4, -1.2, -.1
        painter.setPen(QPen(QColor('#d9e3ea'), 1))
        for i in range(6):
            x = bounds.left()+bounds.width()*i/5
            y = bounds.top()+bounds.height()*i/5
            painter.drawLine(int(x), int(bounds.top()), int(x), int(bounds.bottom()))
            painter.drawLine(int(bounds.left()), int(y), int(bounds.right()), int(y))
        painter.setPen(QColor('#617586'))
        painter.drawText(5, 16, 'Y / m')
        painter.drawText(int(bounds.left()), self.height()-8, '{:.2f}'.format(xmin))
        painter.drawText(self.width()-68, self.height()-8, '{:.2f} X'.format(xmax))
        painter.drawText(2, int(bounds.top()+16), '{:.2f}'.format(ymax))
        painter.drawText(2, int(bounds.bottom()), '{:.2f}'.format(ymin))
        if xmax <= xmin or ymax <= ymin:
            return
        labels, occupied = [], []
        for row in self.rows:
            x, y, _ = row['position']
            if not (xmin <= x <= xmax and ymin <= y <= ymax):
                continue
            px = bounds.left()+(x-xmin)/(xmax-xmin)*bounds.width()
            py = bounds.bottom()-(y-ymin)/(ymax-ymin)*bounds.height()
            color = COLORS.get(row['category'], '#64748b')
            if row.get('status') in ('done', 'review'):
                color = '#aab5bf'
            skipped = row.get('status') == 'unreachable'
            if skipped:
                color = '#c52434'
            painter.setBrush(QColor(color))
            painter.setPen(QPen(QColor('#152c3e'), 3 if row.get('status') == 'reserved' else 1))
            painter.drawEllipse(QRectF(px-6, py-6, 12, 12))
            occupied.append(QRectF(px-7, py-7, 14, 14))
            labels.append((skipped, px, py, row))
        # Prefer the unreachable labels when several instances share a small area.
        metrics = painter.fontMetrics()
        for skipped, px, py, row in sorted(labels, key=lambda item: not item[0]):
            painter.setPen(QColor('#b61929' if skipped else '#243b4d'))
            ident = '#{}'.format(row['id'])
            for text in (ident + ' ' + ('不可达' if skipped else row['category']), ident):
                width, height = metrics.horizontalAdvance(text)+3, metrics.height()
                choices = (QRectF(x, py+dy-height/2, width, height)
                           for dy in (0, -height, height) for x in (px+9, px-9-width))
                rect = next((r for r in choices if bounds.contains(r) and
                             not any(r.intersects(other) for other in occupied)), None)
                if rect is not None:
                    painter.drawText(rect, Qt.AlignCenter, text)
                    occupied.append(rect)
                    break


class SortingWidget(QWidget):
    command_requested = Signal(str)
    parameters_requested = Signal(object)
    refresh_requested = Signal()
    export_requested = Signal()

    def __init__(self):
        super(SortingWidget, self).__init__()
        self.setWindowTitle('AUBO 分拣工作台')
        self.setObjectName('AuboSortingPanel')
        self.resize(1160, 820)
        self._dirty = False
        self._filling = False
        self._rows = None
        self._config = {}
        self._planners = {}
        self._default_pipeline = ''
        self.setStyleSheet('''
            QWidget#AuboSortingPanel { background: #edf3f7; color: #233a4c; }
            QGroupBox { background: white; border: 1px solid #d8e2ea; border-radius: 7px;
                        margin-top: 14px; padding: 12px 8px 8px; font-weight: 600; }
            QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 4px; }
            QPushButton { min-height: 30px; padding: 3px 14px; border-radius: 5px;
                          border: 1px solid #b8cbd9; background: #fff; color: #24465e; }
            QPushButton:hover { background: #e0f2fe; }
            QPushButton:disabled { color: #91a1af; background: #eef2f5; border-color: #dae2e8; }
            QPushButton#start { background: #087e8b; color: white; border-color: #087e8b; }
            QPushButton#stop { background: #b93838; color: white; border-color: #b93838; }
            QPushButton#start:disabled, QPushButton#stop:disabled { background: #ccd7dd; color: #8b9ba7; border-color: #ccd7dd; }
            QTableWidget { border: 0; gridline-color: #e5edf2; background: white; }
            QHeaderView::section { background: #eef4f8; border: 0; padding: 6px; color: #405d72; }
            QPlainTextEdit { background: #f8fafc; border: 1px solid #d8e2ea; border-radius: 4px; }
            QDoubleSpinBox, QSpinBox { min-height: 26px; padding: 2px 5px; }
        ''')
        root = QVBoxLayout(self)
        title = QLabel('AUBO  /  分拣工作台')
        title.setStyleSheet('font-size: 23px; font-weight: 700; padding: 6px 0;')
        header = QHBoxLayout()
        header.addWidget(title)
        self.active_algorithms = QLabel('等待读取算法及速度')
        self.active_algorithms.setTextFormat(Qt.PlainText)
        self.active_algorithms.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.active_algorithms.setWordWrap(True)
        header.addWidget(self.active_algorithms, 1)
        self.choose_algorithms = QPushButton('选择算法')
        header.addWidget(self.choose_algorithms)
        self.review_button = QPushButton('结果核对与绘图')
        header.addWidget(self.review_button)
        root.addLayout(header)
        self.status = QLabel('等待分拣节点连接')
        self.status.setStyleSheet('font-size: 16px; font-weight: 600;')
        root.addWidget(self.status)
        self.detail = QLabel('先连接任务，再前往观察位并启动队列分拣。')
        self.detail.setWordWrap(True)
        root.addWidget(self.detail)
        self.failure = QLabel()
        self.failure.setTextFormat(Qt.PlainText)
        self.failure.setWordWrap(True)
        self.failure.setStyleSheet('color: #a32929; background: #fff0f0; padding: 7px;')
        root.addWidget(self.failure)
        steps = QHBoxLayout()
        self.steps = []
        for index, text in enumerate(('观察', '识别入队', '抓取', '放置', '返位')):
            label = QLabel('{}  {}'.format(index+1, text))
            label.setAlignment(Qt.AlignCenter)
            label.setMinimumHeight(34)
            self.steps.append(label)
            steps.addWidget(label)
        root.addLayout(steps)
        self.action_detail = QLabel('当前动作：等待进度')
        root.addWidget(self.action_detail)
        self.notice = QLabel('界面只读取状态；操作按钮会向任务发送指令。')
        self.notice.setTextFormat(Qt.PlainText)
        self.notice.setWordWrap(True)
        self.notice.setStyleSheet('color: #346480;')
        root.addWidget(self.notice)
        self.health = QLabel('相机：等待  ·  机械臂反馈：等待')
        root.addWidget(self.health)
        self.payload_warning = QLabel('负载碰撞盒已关闭，搬运规划不会检查手持物与周围障碍物的碰撞。')
        self.payload_warning.setStyleSheet('color: #963d07; background: #fff0d9; padding: 5px;')
        self.payload_warning.setWordWrap(True)
        self.payload_warning.hide()
        root.addWidget(self.payload_warning)
        self.tabs = QTabWidget()
        root.addWidget(self.tabs, 1)
        self._overview()
        self._parameters()
        self._history()
        controls = QHBoxLayout()
        self.buttons = {}
        for key, text in ACTIONS:
            button = QPushButton(text)
            button.setObjectName(key)
            button.setEnabled(False)
            button.clicked.connect(lambda checked=False, key=key: self.command_requested.emit(key))
            self.buttons[key] = button
            controls.addWidget(button)
        root.addLayout(controls)
        hint = QLabel('操作顺序：前往观察位 → 等待就绪 → 开始队列分拣。停止任务为软件停止，现场急停请使用硬件按钮。')
        hint.setWordWrap(True)
        hint.setStyleSheet('color: #60798c; font-size: 11px;')
        root.addWidget(hint)

    def _overview(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        splitter = QSplitter(Qt.Horizontal)
        camera_group = QGroupBox('识别画面')
        camera_layout = QVBoxLayout(camera_group)
        self.camera = CameraView()
        camera_layout.addWidget(self.camera)
        self.map_group = QGroupBox('工作台目标 · 平面投影')
        map_layout = QVBoxLayout(self.map_group)
        self.map = QueueMap()
        map_layout.addWidget(self.map)
        splitter.addWidget(camera_group)
        splitter.addWidget(self.map_group)
        layout.addWidget(splitter, 1)
        self.queue_summary = QLabel('实例队列为空')
        layout.addWidget(self.queue_summary)
        self.completed_summary = QLabel('分拣完成（本次运行累计）：等待读取统计')
        self.completed_summary.setTextFormat(Qt.PlainText)
        self.completed_summary.setWordWrap(True)
        self.completed_summary.setStyleSheet('background: #e8f5f3; color: #087e8b; padding: 8px; border-radius: 5px;')
        self.completed_summary.setToolTip('任务成功完成抓取、放置与退离后计数。队列清理、重新观察及刷新界面不清零；任务节点重启后清零。')
        layout.addWidget(self.completed_summary)
        self.mode = QLabel('等待读取任务模式')
        self.mode.setWordWrap(True)
        layout.addWidget(self.mode)
        self.table = QTableWidget(0, 14)
        self.table.setHorizontalHeaderLabels(('入队 ID', '类别', '状态', 'X / m', 'Y / m', '中心 Z / m',
                                             '旋转角度 / °', '夹取宽度 / mm', '检测置信度', '确认帧数', '观测年龄 / s',
                                             '表面 Z / m', '抓取 TCP Z / m', '上层阻挡 ID'))
        self.table.horizontalHeaderItem(5).setToolTip('物体中心高度；叠放物体仍受自身厚度估计影响。')
        self.table.horizontalHeaderItem(11).setToolTip('对齐深度测得的可见表面高度，用于上层优先选择。')
        self.table.horizontalHeaderItem(12).setToolTip('应用抓取参考和 TCP 离桌下限后的下降目标；— 表示高度不满足接近限制。')
        self.table.horizontalHeaderItem(6).setToolTip('缓存物体短边在队列坐标系 XY 平面内相对 X 轴的角度；TCP 还会叠加配置的抓取偏航角。')
        self.table.horizontalHeaderItem(7).setToolTip('缓存检测的夹取方向宽度，单位 mm；它是物体几何尺寸。')
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setAlternatingRowColors(True)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.horizontalHeader().setMinimumSectionSize(65)
        for column in (0, 6, 7, 8, 9, 10):
            self.table.horizontalHeader().setSectionResizeMode(column, QHeaderView.ResizeToContents)
        self.table.verticalHeader().hide()
        self.table.setMinimumHeight(155)
        layout.addWidget(self.table, 1)
        self.tabs.addTab(page, '工位与队列')

    def _parameters(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        note = QLabel('空闲时可应用在线参数。最小闭合行程用于确认夹指收拢量，调整它不会增加夹紧力。')
        note.setWordWrap(True)
        layout.addWidget(note)
        algorithms = QGroupBox('检测与规划算法')
        form = QFormLayout(algorithms)
        self.detector_combo = QComboBox()
        self.detector_combo.addItem('固定检测器', '')
        self.detector_combo.model().item(0).setEnabled(False)
        for key, label in DETECTION_MODELS.items():
            self.detector_combo.addItem(label, key)
        self.detector_combo.setEnabled(False)
        self.detector_combo.currentIndexChanged.connect(self._mark_dirty)
        self.detector_actual = QLabel('尚未连接')
        form.addRow('检测模型', self.detector_combo)
        form.addRow('实际检测模型', self.detector_actual)
        self.pipeline_combo = QComboBox()
        self.planner_combo = QComboBox()
        self.pipeline_combo.setEnabled(False)
        self.planner_combo.setEnabled(False)
        self.planner_actual = QLabel('尚未连接')
        self.planner_note = QLabel('等待读取 MoveIt 已加载的规划算法。')
        self.planner_note.setWordWrap(True)
        form.addRow('规划管线', self.pipeline_combo)
        form.addRow('具体算法', self.planner_combo)
        form.addRow('服务器实际选择', self.planner_actual)
        form.addRow(self.planner_note)
        self.pipeline_combo.currentIndexChanged.connect(self._pipeline_changed)
        self.planner_combo.currentIndexChanged.connect(self._mark_dirty)
        self._fill_planners('', '')
        self.planner_actual.setWordWrap(True)
        for combo in (self.pipeline_combo, self.planner_combo):
            combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
            combo.setMinimumContentsLength(12)
        parameter_body = QWidget()
        body = QHBoxLayout(parameter_body)
        body.setContentsMargins(0, 0, 0, 0)
        options = QVBoxLayout()
        body.addLayout(options, 4)
        options.addWidget(algorithms)
        self.camera_options = QGroupBox('相机采集与 YOLO 输入')
        camera = QGridLayout(self.camera_options)
        self.input_actual = QLabel('等待相机图像')
        self.resolution_combo = QComboBox()
        for name, (w,h,dw,dh) in PROFILES.items():
            self.resolution_combo.addItem(f'彩色 {w} × {h}   ·   深度 {dw} × {dh}', name)
        self.resolution_combo.setCurrentIndex(self.resolution_combo.findData(read_profile()))
        self.save_resolution = QPushButton('保存下次启动分辨率')
        self.save_resolution.clicked.connect(self._save_resolution)
        self.resolution_note = QLabel('重启采集后生效。PyTorch 跟随彩色图像长边，TensorRT 使用引擎固定尺寸。')
        self.resolution_note.setWordWrap(True)
        camera.addWidget(QLabel('当前输入'), 0, 0)
        camera.addWidget(self.input_actual, 0, 1, 1, 2)
        camera.addWidget(QLabel('下次启动'), 1, 0)
        camera.addWidget(self.resolution_combo, 1, 1)
        self.input_actual.setWordWrap(True)
        camera.addWidget(self.save_resolution, 2, 1)
        camera.addWidget(self.resolution_note, 3, 0, 1, 3)
        camera.setColumnStretch(1, 1)
        self.camera_options.hide()
        options.addWidget(self.camera_options)
        options.addStretch()
        controls = QGroupBox('抓取与分拣参数')
        grid = QGridLayout(controls)
        grid.setColumnStretch(1, 1)
        body.addWidget(controls, 5)
        grid.addWidget(QLabel('参数'), 0, 0)
        grid.addWidget(QLabel('编辑值'), 0, 1)
        grid.addWidget(QLabel('服务器实际值'), 0, 2)
        self.editors, self.actual = {}, {}
        self.payload_checkbox = QCheckBox('检查手持物碰撞')
        self.payload_checkbox.setEnabled(False)
        self.payload_checkbox.toggled.connect(self._mark_dirty)
        self.payload_checkbox.toggled.connect(self._payload_note)
        self.actual['use_payload_collision'] = QLabel('尚未连接')
        grid.addWidget(QLabel('MoveIt 负载碰撞盒'), 1, 0)
        grid.addWidget(self.payload_checkbox, 1, 1)
        grid.addWidget(self.actual['use_payload_collision'], 1, 2)
        self.payload_note = QLabel()
        self.payload_note.setWordWrap(True)
        self.payload_note.setStyleSheet('color: #9a440e;')
        grid.addWidget(self.payload_note, 2, 0, 1, 3)
        for index, (key, label, low, high, step, decimals) in enumerate(PARAMETERS, 3):
            editor = QSpinBox() if decimals == 0 else QDoubleSpinBox()
            editor.setRange(low, high)
            editor.setSingleStep(step)
            if decimals:
                editor.setDecimals(decimals)
            editor.setEnabled(False)
            editor.valueChanged.connect(self._mark_dirty)
            editor.setToolTip(key)
            if key == 'inspire_min_closure':
                editor.setToolTip('从全开上限算起的最小收拢量。上限 1000、行程 50 时，夹持开度必须 ≤ 950。此项不改变夹力。')
            elif key == 'sorting_confidence':
                editor.setToolTip('同时更新 YOLO 和深度几何筛选。生效后清空旧目标，重新积累观测。')
            elif key == 'stacked_grasp_offset_z':
                editor.setToolTip('正值抬高上层物体的抓取 TCP，例如 0.010 表示 +1 cm；空闲时应用。检测中心和表面高度不变。')
            elif key == 'stacked_support_min_height':
                editor.setToolTip('估计底面 Z=中心 Z−自身厚度/2；比桌面高至少该值才应用上层 Z 修正。依赖物体厚度先验。')
            self.editors[key] = editor
            self.actual[key] = QLabel('尚未连接')
            grid.addWidget(QLabel(label), index, 0)
            grid.addWidget(editor, index, 1)
            grid.addWidget(self.actual[key], index, 2)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setWidget(parameter_body)
        layout.addWidget(scroll, 1)
        row = QHBoxLayout()
        self.apply_button = QPushButton('应用在线参数')
        self.apply_button.setStyleSheet('QPushButton:enabled { background: #087e8b; color: white; }')
        self.apply_button.setEnabled(False)
        self.apply_button.clicked.connect(self._request_parameters)
        refresh = QPushButton('读取实际值 / 放弃编辑')
        refresh.clicked.connect(self.refresh_requested.emit)
        export = QPushButton('导出参数记录 YAML')
        export.clicked.connect(self.export_requested.emit)
        row.addWidget(self.apply_button)
        row.addWidget(refresh)
        row.addWidget(export)
        row.addStretch()
        layout.addLayout(row)
        self.parameter_note = QLabel('等待在线参数服务器。')
        self.parameter_note.setWordWrap(True)
        layout.addWidget(self.parameter_note)
        self.tabs.addTab(page, '在线调参与算法')
        self.choose_algorithms.clicked.connect(lambda: self.tabs.setCurrentWidget(page))

    @staticmethod
    def _combo_choices(combo, choices, selected, default_label):
        blocked = combo.blockSignals(True)
        combo.clear()
        combo.addItem(default_label, '')
        for value in choices:
            combo.addItem(value, value)
        if selected and combo.findData(selected) < 0:
            combo.addItem(selected + '（未在列表中）', selected)
        combo.setCurrentIndex(max(0, combo.findData(selected)))
        combo.blockSignals(blocked)

    def _fill_planners(self, pipeline=None, planner=None):
        if pipeline is None:
            pipeline = self.pipeline_combo.currentData() or ''
        if planner is None:
            planner = self.planner_combo.currentData() or ''
        default_label = 'MoveIt 默认' + ('（{}）'.format(self._default_pipeline) if self._default_pipeline else '')
        self._combo_choices(self.pipeline_combo, sorted(self._planners), pipeline, default_label)
        self._combo_choices(self.planner_combo, self._planners.get(pipeline or self._default_pipeline, []),
                            planner, '管线默认算法')

    def _save_resolution(self):
        name = self.resolution_combo.currentData()
        try:
            save_profile(name)
        except (ValueError, OSError) as error:
            self.resolution_note.setText('保存失败：' + str(error))
            return
        self.resolution_note.setText(f'已保存 {name}。下次启动实机分拣时生效，当前图像流不变。')
        self.log(self.resolution_note.text())

    def _payload_note(self, *_):
        disabled = (self._config.get('use_payload_collision', True) is False or
                    not self.payload_checkbox.isChecked())
        self.payload_note.setVisible(disabled and 'use_payload_collision' in self._config)
        self.payload_note.setText('关闭后 MoveIt 不再检查手持物与支架、容器等的碰撞。仅在空载时切换。'
                                  if disabled and 'use_payload_collision' in self._config else '')

    def _pipeline_changed(self, *args):
        self._fill_planners(planner='')
        self._mark_dirty()

    def _request_parameters(self):
        values = {key: editor.value() for key, editor in self.editors.items() if key in self._config and editor.isEnabled()}
        if self.payload_checkbox.isEnabled():
            values['use_payload_collision'] = self.payload_checkbox.isChecked()
        if self.pipeline_combo.isEnabled():
            values.update(planning_pipeline=self.pipeline_combo.currentData() or '',
                          planner_id=self.planner_combo.currentData() or '')
        if self.detector_combo.isEnabled():
            values['detection_model'] = self.detector_combo.currentData()
        self.parameters_requested.emit(values)

    def _history(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        self.history = QPlainTextEdit()
        self.history.setReadOnly(True)
        self.history.setMaximumBlockCount(400)
        layout.addWidget(self.history)
        self.tabs.addTab(page, '过程记录')

    def _mark_dirty(self, *args):
        if not self._filling:
            self._dirty = True
            self.parameter_note.setText('编辑值尚未应用。')

    def log(self, text):
        self.history.appendPlainText('{}  {}'.format(datetime.datetime.now().strftime('%H:%M:%S'), text))

    def configuration(self, config, force=False):
        first = not self._config
        self._config = dict(config)
        self._filling = True
        for key, editor in self.editors.items():
            if key in config:
                self.actual[key].setText(str(config[key]))
                if force or not self._dirty:
                    editor.setValue(config[key])
        payload = config.get('use_payload_collision')
        self.actual['use_payload_collision'].setText('未提供' if payload is None else '开启' if payload else '关闭')
        if force or not self._dirty:
            self.payload_checkbox.setChecked(bool(payload))
        self._payload_note()
        if all(key in config for key in PLANNER_PARAMETERS):
            self.planner_actual.setText('{} / {}'.format(config['planning_pipeline'] or 'MoveIt 默认',
                                                        config['planner_id'] or '管线默认算法'))
            if force or not self._dirty:
                # Do not rebuild an open dropdown on the 5 Hz render timer.
                if (force or self.pipeline_combo.currentData() != config['planning_pipeline'] or
                        self.planner_combo.currentData() != config['planner_id']):
                    self._fill_planners(config['planning_pipeline'], config['planner_id'])
        else:
            self.planner_actual.setText('当前节点未提供算法在线参数')
        detector = config.get('detection_model', '')
        self.detector_actual.setText(DETECTION_MODELS.get(detector, '固定检测器'))
        self.active_algorithms.setText('{}  ·  {}  ·  速度 {}  加速度 {}'.format(
            self.detector_actual.text(), self.planner_actual.text(),
            config.get('velocity_scaling', '—'), config.get('acceleration_scaling', '—')))
        if force or not self._dirty:
            self.detector_combo.setCurrentIndex(max(0, self.detector_combo.findData(detector)))
        self._filling = False
        if force:
            self._dirty = False
        if first or force:
            missing = [key for key in self.editors if key not in config]
            self.parameter_note.setText('部分参数在当前分拣节点不可用。' if missing else '已读取服务器实际值；修改后点击应用。')

    def render(self, data):
        state = state_code(data.get('state', ''))
        connected = data.get('connected', False)
        self.status.setText(STATES.get(state, state or '等待连接') if connected else '分拣节点未连接')
        self.detail.setText(data.get('state', '') if connected else '检查分拣 launch 是否已启动；界面会自动重连。')
        self.detail.setTextFormat(Qt.PlainText)
        failure = data.get('failure', '')
        self.failure.setText(failure)
        self.failure.setVisible(bool(failure))
        active_step = process_step(state, data.get('progress')) if connected else -1
        progress = data.get('progress') or {}
        self.action_detail.setText('当前动作：{}  {}'.format(
            PHASES.get(progress.get('phase'), '等待进度'), progress.get('description', '')))
        self.action_detail.setTextFormat(Qt.PlainText)
        for index, label in enumerate(self.steps):
            color = '#087e8b' if index == active_step else '#dfe9f0'
            label.setStyleSheet('border-radius: 5px; padding: 5px; background: {}; color: {};'.format(
                color, 'white' if index == active_step else '#547086'))
        hardware = data.get('hardware', {})
        hardware_fresh = time.monotonic()-data.get('hardware_at', 0.) < 3.
        fault = hardware_fresh and (hardware.get('feedback_timeout_latched') == 'true' or
                                    hardware.get('stream_fault_latched') == 'true' or
                                    hardware.get('controller_connected') == 'false')
        source = {'push': '推送', 'query_latched': '独立查询', 'timer_query': '定时查询'}.get(
            hardware.get('feedback_source'), '等待')
        camera_ok = time.monotonic()-data.get('image_at', 0.) < 3.
        age = hardware.get('feedback_sample_age_ms', '—') if hardware_fresh else '—'
        self.health.setText('相机：{}  ·  关节反馈：{} / {} ms  ·  控制：{}  ·  {}'.format(
            '画面正常' if camera_ok else '等待图像', source if hardware_fresh else '未接入', age,
            '故障锁停' if fault else ('已连接' if hardware_fresh else '等待诊断'), data.get('summary', '')))
        services = data.get('services', set())
        enabled = available_actions(state, connected, data.get('pending', False), fault)
        queue_mode = (data.get('cell') or {}).get('continuous_sorting')
        if queue_mode is False:
            enabled['start'] = False
        vision=data.get('vision_phase','')
        vision_label='抓放阶段屏蔽' if vision=='masked' else ('预抓取遮挡保护' if
            vision=='approach' and data.get('target_occluded') else ('观测目标' if vision in ('approach','collect') else '未采集'))
        policy_label='上层优先，同层按检测置信度' if data.get('selection_policy')=='top_first' else '入队顺序'
        self.mode.setText(('队列模式 · {} · 感知：{} · 累计合并 {} 次重复记录'.format(
            policy_label,vision_label,data.get('merged_detections_total',0))) if queue_mode else
            '当前任务未启用队列模式；请重启分拣 launch 加载新配置后开始。')
        self.mode.setStyleSheet('color: {};'.format('#52788a' if queue_mode else '#a04b19'))
        for key, button in self.buttons.items():
            button.setEnabled(enabled[key] and key in services)
        config = data.get('config', {})
        planners = data.get('planners', {})
        default_pipeline = data.get('default_pipeline', '')
        if planners != self._planners or default_pipeline != self._default_pipeline:
            self._planners = planners
            self._default_pipeline = default_pipeline
            self._fill_planners()
        if config:
            self.configuration(config)
        else:
            self._config = {}
            for label in self.actual.values():
                label.setText('尚未连接')
            self.planner_actual.setText('尚未连接')
            self.detector_actual.setText('尚未连接')
            self.active_algorithms.setText('等待读取算法及速度')
        idle = connected and state in IDLE_STATES and not data.get('pending') and not fault
        supported = all(key in config for key in PLANNER_PARAMETERS)
        external = data.get('external_planning_service', '')
        self.pipeline_combo.setEnabled(idle and supported and bool(planners) and not external)
        selected_pipeline = self.pipeline_combo.currentData() or default_pipeline
        self.planner_combo.setEnabled(self.pipeline_combo.isEnabled() and selected_pipeline in planners)
        self.detector_combo.setEnabled(idle and config.get('detection_model') in DETECTION_MODELS
                                       and data.get('detector_switch_available', False))
        if external:
            planner_note = '当前使用外部规划服务 {}；请通过原启动入口配置算法。'.format(external)
        elif not supported:
            planner_note = '算法在线切换需要编译并重启新版分拣节点。'
        elif not planners:
            planner_note = data.get('planner_error') or '等待读取 MoveIt 已加载的规划算法。'
        else:
            planner_note = '选择后点击“应用在线参数”。仅列出 MoveIt 已加载的算法；NSG 需先加载对应管线。'
        self.planner_note.setText(planner_note)
        for key, editor in self.editors.items():
            editor.setEnabled(idle and key in config)
        cell = data.get('cell') or {}
        inspire = cell.get('gripper_backend') == 'inspire'
        self.payload_warning.setVisible(inspire and bool(cell.get('payload_touch_links')) and
                                        config.get('use_payload_collision') is False)
        closure = self.editors['inspire_min_closure']
        tolerance = cell.get('inspire_open_tolerance')
        if inspire and type(tolerance) is int and 0 <= tolerance <= 50:
            previous = closure.blockSignals(True)
            closure.setRange(tolerance+1, 999-tolerance)
            closure.blockSignals(previous)
        closure.setEnabled(idle and inspire and 'inspire_min_closure' in config)
        self.editors['sorting_confidence'].setEnabled(idle and 'sorting_confidence' in config and
            bool(cell.get('online_detection')) and data.get('detector_settings_available', False))
        self.payload_checkbox.setEnabled(idle and 'use_payload_collision' in config and inspire and
            bool(cell.get('continuous_sorting') and cell.get('payload_touch_links')) and cell.get('height_mode')=='depth')
        mode = cell.get('camera_resolution')
        self.camera_options.setVisible(bool(mode))
        self.resolution_combo.setEnabled(mode == 'saved')
        self.save_resolution.setEnabled(mode == 'saved')
        image = data.get('image')
        rgb = f'{image.width()} × {image.height()}' if image is not None and camera_ok else '等待图像'
        size = data.get('yolo_size') or '—'
        detector = 'TensorRT 固定' if data.get('fixed_engine') else 'YOLO 长边'
        suffix = '' if mode == 'saved' else ('  ·  外部相机' if mode=='external' else '  ·  启动参数指定')
        self.input_actual.setText(f'彩色 {rgb}    ·    {detector} {size}{suffix}')
        self.apply_button.setEnabled(idle and bool(config))
        self.camera.image = data.get('image')
        self.camera.update()
        rows = data.get('rows', [])
        self.map.rows = rows
        self.map.cell = data.get('cell', {})
        self.map.update()
        self.map_group.setTitle('工作台目标 · {}'.format(data.get('frame') or '等待坐标系'))
        counts = {status: sum(row.get('status') == status for row in rows) for status in QUEUE_STATES}
        allowed = ', '.join((data.get('cell') or {}).get('sort_classes') or [])
        self.queue_summary.setText('队列 {} 个  ·  可领取 {}  ·  不可达 {}  ·  执行中 {}  ·  队列内已完成 {}  |  允许类别：{}'.format(
            len(rows), counts['ready'], counts['unreachable'], counts['reserved'], counts['done'], allowed or '等待读取'))
        statistics = data.get('completed_counts')
        if data.get('completion_error'):
            self.completed_summary.setText('分拣完成统计：数据异常，等待有效上报')
        elif isinstance(statistics, dict):
            values = statistics.get('counts', {})
            categories = list(dict.fromkeys(list((data.get('cell') or {}).get('sort_classes') or []) + list(values)))
            summary = '，'.join('{}：{}'.format(category, values.get(category, 0)) for category in categories)
            self.completed_summary.setText('分拣完成（本次运行累计）：{}  |  合计：{}'.format(summary or '暂无类别', statistics['total']))
        else:
            self.completed_summary.setText('分拣完成（本次运行累计）：等待读取统计')
        if rows is not self._rows:
            self._rows = rows
            self.table.setRowCount(len(rows))
            for i, row in enumerate(rows):
                values = [str(row['id']), row['category'], QUEUE_STATES.get(row.get('status'), '未知')]
                if row.get('association_pending'):
                    values[2] += ' · 关联复核中'
                values += ['{:.3f}'.format(v) for v in row['position']]
                values += ['{:.1f}'.format(math.degrees(row['grasp_angle'])) if row.get('grasp_angle') is not None else '—',
                           '{:.1f}'.format(row['grasp_width'] * 1000) if row.get('grasp_width') is not None else '—']
                values += ['{:.2f}'.format(float(row['detection_confidence'])) if 'detection_confidence' in row else '—',
                           str(row.get('observations', '')), '{:.2f}'.format(float(row.get('age', 0.)))]
                values += ['{:.3f}'.format(row[key]) if row.get(key) is not None else '—'
                           for key in ('surface_z', 'grasp_z')]
                values += [str(row['blocked_by']) if row.get('blocked_by') else '—']
                for j, value in enumerate(values):
                    item = QTableWidgetItem(value)
                    if j == 12 and row.get('grasp_z_correction') is not None:
                        item.setToolTip('该目标的上层 Z 修正：{:+.3f} m；显示高度已包含修正和 TCP 离桌下限。'.format(row['grasp_z_correction']))
                    if row.get('status') == 'reserved':
                        item.setBackground(QColor('#d9f3ed'))
                    elif row.get('status') == 'unreachable':
                        item.setBackground(QColor('#ffe7e7'))
                        item.setForeground(QColor('#aa1526'))
                        phase = '抬升' if row.get('unreachable_stage') == 'LIFT' else '预抓取'
                        item.setToolTip(phase + '位置超出机械臂垂直抓取范围，队列将跳过此目标。')
                    self.table.setItem(i, j, item)
