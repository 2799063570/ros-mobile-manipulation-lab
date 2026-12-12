"""Qt workbench for the paired detection and real-workcell planning experiments."""
from io import BytesIO
import json
from collections import Counter
import os
from pathlib import Path
import shutil
import signal
import sys
from tempfile import TemporaryDirectory
from threading import Thread
from uuid import uuid4
from xmlrpc.client import Error as XmlRpcError, ServerProxy, Transport

from genpy.message import fill_message_args
from moveit_msgs.msg import DisplayTrajectory, RobotState, RobotTrajectory
from python_qt_binding.QtCore import QProcess, QTimer, Qt, Signal
from python_qt_binding.QtGui import QImage, QPixmap
from python_qt_binding.QtWidgets import (
    QAbstractItemView, QApplication, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
    QFileDialog, QFormLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QInputDialog, QLabel, QLineEdit, QMessageBox, QPushButton, QSizePolicy,
    QSplitter, QTabWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)
import rosgraph
import roslib.packages
import rospy
from sensor_msgs.msg import Image
from tf import TransformListener
from visualization_msgs.msg import MarkerArray

from aubo_perception.image_codec import image_message_to_bgr
from aubo_perception.srv import CompareDetections
from .box_editor import BOX_PREVIEW_TOPIC, BoxView, preview_markers
from .box_scene import apply_boxes, box_document, read_boxes
from .detection_experiment import MODELS, save_capture
from .paired_joints import (
    DEFAULT_ACCELERATION_SCALE, DEFAULT_PLOT_WIDTH_MM, DEFAULT_VELOCITY_SCALE, JOINTS, METHODS,
    PLOT_FILES, PLOT_HEIGHTS_MM, PLOT_MAX_HEIGHT_MM, PLOT_TYPES, PLOT_WIDTH_RANGE_MM, available_runs,
    execution_duration, joint_figure, last_return_source, load_run, ordered, pair_folders, plot_size_mm,
    read_json, save_json, tcp_position_errors, trajectory_metrics,
)
from .ros_codec import to_dict
from .srv import ReadRvizGoal

PLANNERS = {'nsg': 'NSG-RRT-Connect', 'rrt_connect': 'RRT-Connect'}
PAIRED_SERVICES = {'/thesis_experiment/' + name
                   for name in ('snapshot_scene', 'nsg_native_on_scene', 'rrt_on_scene', 'retime_on_scene')}
RVIZ_GOAL_SERVICE = '/thesis_experiment/read_rviz_goal'


class MasterTransport(Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 1.5
        return connection


def button(title, callback, layout):
    widget = QPushButton(title)
    widget.clicked.connect(callback)
    layout.addWidget(widget)
    return widget


def combo(options):
    widget = QComboBox()
    for key, label in options.items():
        widget.addItem(label, key)
    return widget


class Directory(QWidget):
    selected = Signal()

    def __init__(self, default):
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.path = QLineEdit(default)
        layout.addWidget(self.path, 1)
        button('浏览…', self.browse, layout)

    def browse(self):
        selected = QFileDialog.getExistingDirectory(self, '选择记录目录', self.path.text())
        if selected:
            self.path.setText(selected)
            self.selected.emit()

    def value(self):
        value = self.path.text().strip()
        if not value:
            raise ValueError('请填写保存目录')
        return Path(value).expanduser().resolve()


class ExperimentTab(QWidget):
    completed = Signal(object, object, str)

    def __init__(self):
        super().__init__()
        self.layout = QVBoxLayout(self)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setTextFormat(Qt.PlainText)
        self.busy = False
        self.completed.connect(self.finish)

    def run(self, operation, callback, text):
        if self.busy:
            return
        self.set_busy(True, text)

        def work():
            try:
                self.completed.emit(callback, operation(), '')
            except Exception as error:
                self.completed.emit(callback, None, str(error))
        Thread(target=work, daemon=True).start()

    def finish(self, callback, value, error):
        self.set_busy(False)
        if error:
            self.status.setText(error)
            return
        try:
            callback(value)
        except (OSError, ValueError, RuntimeError, KeyError) as exc:
            self.status.setText(str(exc))

    def set_busy(self, active, text=''):
        self.busy = active
        if text:
            self.status.setText(text)
        self.update_controls()


class ResultImage(QLabel):
    def __init__(self):
        super().__init__()
        self.image = None
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(240, 160)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Expanding)

    def show_image(self, bgr):
        rgb = bgr[:, :, ::-1].copy()
        self.show_qimage(QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], QImage.Format_RGB888).copy())

    def show_qimage(self, image):
        self.image = image
        self.refresh()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.refresh()

    def refresh(self):
        if self.image is not None:
            self.setPixmap(QPixmap.fromImage(self.image).scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))


class DetectionTab(ExperimentTab):
    def __init__(self):
        super().__init__()
        self.last = None
        self.camera_topic = rospy.get_param('~image_topic', '/camera/color/image_raw')
        self.service = rospy.get_param('~comparison_service', '/thesis_detection/compare')
        top = QFormLayout()
        self.directory = Directory(rospy.get_param('~detection_dir', '~/aubo_experiments/detection'))
        top.addRow('相机', QLabel(self.camera_topic))
        top.addRow('保存目录', self.directory)
        self.layout.addLayout(top)
        actions = QHBoxLayout()
        self.capture_button = button('捕获一帧并比较', self.capture, actions)
        self.save_button = button('保存本帧', self.save, actions)
        actions.addStretch()
        self.layout.addLayout(actions)
        images = QHBoxLayout()
        self.views, self.details = {}, {}
        for name, label in MODELS.items():
            group = QGroupBox(label)
            column = QVBoxLayout(group)
            self.views[name] = ResultImage()
            self.details[name] = QLabel()
            self.details[name].setWordWrap(True)
            self.details[name].setTextFormat(Qt.PlainText)
            column.addWidget(self.views[name], 1)
            column.addWidget(self.details[name])
            images.addWidget(group, 1)
        self.layout.addLayout(images, 1)
        self.layout.addWidget(self.status)
        self.update_controls()

    def update_controls(self):
        self.capture_button.setEnabled(not self.busy)
        self.save_button.setEnabled(self.last is not None and not self.busy)

    def capture(self):
        def compare():
            rospy.wait_for_service(self.service, timeout=5)
            message = rospy.wait_for_message(self.camera_topic, Image, timeout=5)
            if message.header.stamp.is_zero() or not 0 <= (rospy.Time.now() - message.header.stamp).to_sec() <= 1:
                raise ValueError('相机图像时间戳无效或超过 1 秒')
            result = rospy.ServiceProxy(self.service, CompareDetections)(message)
            if not result.success:
                raise RuntimeError(result.message)
            images = {'original': image_message_to_bgr(message)}
            predictions = {}
            for method in MODELS:
                detected = getattr(result, method)
                annotated = getattr(result, method + '_image')
                if detected.header != message.header or annotated.header != message.header:
                    raise ValueError('返回图像或预测的时间戳与捕获帧不一致')
                images[method] = image_message_to_bgr(annotated)
                predictions[method] = [to_dict(item) for item in detected.detections]
            return dict(schema_version=1, camera_topic=self.camera_topic, header=to_dict(message.header),
                        width=message.width, height=message.height, predictions=predictions,
                        metadata=json.loads(result.metadata_json)), images
        self.last = None
        for method, view in self.views.items():
            view.image = None
            view.clear()
            self.details[method].clear()
        self.run(compare, self.show_result, '正在捕获同一帧并运行两个模型…')

    def show_result(self, retained):
        self.last = retained
        record, images = retained
        for method in MODELS:
            self.views[method].show_image(images[method])
            detections = [item for item in record['predictions'][method]
                          if item['confidence'] >= record['metadata']['display_confidence']]
            counts = {}
            for item in detections:
                name = item['class_name']
                counts[name] = counts.get(name, 0) + 1
            self.details[method].setText('{} 个 · {:.1f} ms   {}'.format(
                len(detections), record['metadata']['inference_ms'][method],
                '  '.join('{} × {}'.format(name, count) for name, count in sorted(counts.items()))))
        self.status.setText('RGB 时间戳 {}.{:09d} · 预览置信度 ≥ {:.3f}'.format(
            record['header']['stamp']['secs'], record['header']['stamp']['nsecs'],
            record['metadata']['display_confidence']))
        self.update_controls()

    def save(self):
        try:
            root = self.directory.value()
        except ValueError as error:
            self.status.setText(str(error))
            return
        record, images = self.last

        def done(path):
            self.last = None
            self.status.setText('已保存 ' + str(path))
            self.update_controls()

        self.run(lambda: save_capture(root, record, images), done, '正在保存本帧…')


class PlanningTab(ExperimentTab):
    columns = ('编号', '中心 X / m', '中心 Y / m', '中心 Z / m', '长 / m', '宽 / m', '高 / m', '偏航 / °')
    graph_received = Signal(object)

    def __init__(self, workspace):
        super().__init__()
        self.workspace = workspace
        self.scene_file = workspace / 'boxes.json'
        self.pair = None
        self.endpoints = {}
        self.goal_source = ''
        self.ready = {}
        self.return_source = None
        self.operation = ''
        self.callback = None
        self.services, self.publishers = set(), set()
        self.checking_graph = False
        self.master_uri = rosgraph.get_master_uri()
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.started.connect(self.update_controls)
        self.process.finished.connect(self.process_finished)
        self.process.errorOccurred.connect(self.process_error)
        executables = roslib.packages.find_node('aubo_thesis_experiments', 'paired_joint_experiment.py') or []
        self.cli = next(iter(executables), '')
        self.joint_topic = rospy.get_param('~joint_states', '/joint_states')
        self.controller = rospy.get_param('~controller', '/aubo_i5/aubo_i5_controller/follow_joint_trajectory')
        self.execute_action = rospy.get_param('~execute_action', '/execute_trajectory')
        self.transforms = TransformListener()
        self.preview_publisher = rospy.Publisher('/move_group/display_planned_path', DisplayTrajectory, queue_size=1, latch=True)
        self.box_preview_publisher = rospy.Publisher(BOX_PREVIEW_TOPIC, MarkerArray, queue_size=1, latch=True)

        self.controls = QWidget()
        controls_layout = QVBoxLayout(self.controls)
        controls_layout.setContentsMargins(0, 0, 0, 0)
        form = QFormLayout()
        controls_layout.addLayout(form)
        self.layout.addWidget(self.controls, 1)
        self.backend_status = QLabel('正在检查 MoveIt 连接…')
        self.backend_status.setWordWrap(True)
        form.addRow(self.backend_status)
        self.directory = Directory(rospy.get_param('~planning_dir', '~/aubo_experiments/planning'))
        form.addRow('保存目录', self.directory)
        self.frame = QLineEdit(rospy.get_param('~planning_frame', 'base_link'))
        self.frame.setMaximumWidth(150)
        self.table = QTableWidget(0, len(self.columns))
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setHorizontalHeaderLabels(self.columns)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setFixedHeight(108)
        form.addRow('盒子障碍物', self.table)
        self.frame.textChanged.connect(self.scene_edited)
        self.table.itemChanged.connect(self.scene_edited)
        scene_actions = QHBoxLayout()
        button('添加盒子', self.add_box, scene_actions)
        self.read_scene_button = button('读取已应用盒子', self.read_scene, scene_actions)
        button('删除选中行', self.remove_box, scene_actions)
        self.apply_scene_button = button('应用到 PlanningScene', self.apply_scene, scene_actions)
        self.fit_views_button = button('适合视图', self.fit_box_views, scene_actions)
        scene_actions.addStretch()
        scene_actions.addWidget(QLabel('盒子坐标系'))
        scene_actions.addWidget(self.frame)
        form.addRow(scene_actions)
        projections = QHBoxLayout()
        self.box_views = [BoxView(), BoxView(side=True)]
        for view in self.box_views:
            view.selected.connect(self.table.selectRow)
            view.edited.connect(self.move_or_resize_box)
            projections.addWidget(view, 1)
        controls_layout.addLayout(projections, 1)
        self.box_note = QLabel()
        self.box_note.setWordWrap(True)
        controls_layout.addWidget(self.box_note)
        form = QFormLayout()
        controls_layout.addLayout(form)
        self.table.itemSelectionChanged.connect(self.refresh_boxes)
        endpoints = QHBoxLayout()
        self.capture_buttons = {
            'start': button('记录实机起点', lambda: self.capture('start'), endpoints),
            'goal': button('记录实机终点', lambda: self.capture('goal'), endpoints),
        }
        self.rviz_goal_button = button('记录 RViz 终点', self.capture_rviz_goal, endpoints)
        self.endpoint_info = QLabel('起点待记录 · 终点待记录')
        endpoints.addWidget(self.endpoint_info, 1)
        form.addRow('六轴起终点', endpoints)
        self.scales = {}
        settings = QHBoxLayout()
        for key, label, low, high, initial in (
            ('velocity', '速度比例', .01, 1., DEFAULT_VELOCITY_SCALE),
            ('acceleration', '加速度比例', .01, 1., DEFAULT_ACCELERATION_SCALE),
            ('planning-time', '规划预算 / s', .1, 120., 5.),
        ):
            editor = QDoubleSpinBox()
            editor.setRange(low, high)
            editor.setValue(initial)
            editor.valueChanged.connect(self.invalidate_pair)
            self.scales[key] = editor
            settings.addWidget(QLabel(label))
            settings.addWidget(editor)
        self.order = combo(PLANNERS)
        self.order.currentIndexChanged.connect(self.invalidate_pair)
        settings.addWidget(QLabel('先运行'))
        settings.addWidget(self.order)
        form.addRow(settings)

        comparison = QHBoxLayout()
        self.plan_button = button('配对规划', self.plan, comparison)
        self.method = combo(PLANNERS)
        self.method.currentIndexChanged.connect(self.update_controls)
        comparison.addWidget(self.method)
        self.preview_button = button('在 RViz 预览', self.preview, comparison)
        self.execute_button = button('执行所选轨迹', self.execute, comparison)
        self.return_button = button('原路返回起点', self.return_to_start, comparison)
        self.open_pair_button = button('打开已保存配对', self.open_pair, comparison)
        self.export_button = button('保存规划与执行记录', self.export, comparison)
        self.layout.addLayout(comparison)
        self.result = QLabel()
        self.result.setWordWrap(True)
        self.result.setTextFormat(Qt.PlainText)
        self.layout.addWidget(self.result)
        commands = QHBoxLayout()
        self.cancel_button = button('请求停止执行', self.cancel, commands)
        self.synchronize_button = button('调整配对执行时长', self.synchronize, commands)
        self.layout.addLayout(commands)
        self.layout.addWidget(self.status)
        self.status.setText('测量并摆放实物盒子后同步场景。空表应用后可做无实验盒子的对照。')
        self.update_controls()
        self.refresh_boxes()
        self.graph_received.connect(self.update_graph)
        self.graph_timer = QTimer(self)
        self.graph_timer.timeout.connect(self.check_graph)
        self.graph_timer.start(1500)
        self.check_graph()

    def check_graph(self):
        if self.checking_graph:
            return
        self.checking_graph = True

        def read_graph():
            try:
                master = rosgraph.Master(rospy.get_name(), master_uri=self.master_uri)
                with ServerProxy(self.master_uri, transport=MasterTransport()) as proxy:
                    master.handle = proxy
                    publishers, _, services = master.getSystemState()
                state = ({name for name, _ in services}, {name for name, _ in publishers}, '')
            except (OSError, ValueError, XmlRpcError, rosgraph.MasterException) as error:
                state = (set(), set(), str(error) or type(error).__name__)
            self.graph_received.emit(state)

        Thread(target=read_graph, daemon=True).start()

    def update_graph(self, state):
        self.checking_graph = False
        self.services, self.publishers, error = state
        if error:
            self.backend_status.setText(f'连接 ROS master 失败 · {self.master_uri} · {error}。工作台会自动重试。')
            self.update_controls()
            return
        if not {'/get_planning_scene', '/apply_planning_scene'} <= self.services:
            text = '等待 MoveIt 场景服务。可以先编辑草稿，请在同一 ROS master 启动实机工位。'
        elif not PAIRED_SERVICES <= self.services:
            text = 'MoveIt 场景已连接，等待配对规划服务。'
        elif '/nsg/plan_motion/status' not in self.publishers:
            text = 'MoveIt 和配对规划服务已连接，等待 NSG 后端。'
        else:
            text = 'MoveIt、配对规划和 NSG 已连接。'
        if self.joint_topic not in self.publishers:
            text += f' 等待关节反馈 {self.joint_topic}。'
        self.backend_status.setText(text)
        self.update_controls()

    def update_controls(self):
        idle = not self.busy
        self.controls.setEnabled(idle)
        self.read_scene_button.setEnabled(idle and '/get_planning_scene' in self.services)
        self.apply_scene_button.setEnabled(idle and {'/get_planning_scene', '/apply_planning_scene'} <= self.services)
        for capture_button in self.capture_buttons.values():
            capture_button.setEnabled(idle and self.joint_topic in self.publishers)
        has_rviz_reader = RVIZ_GOAL_SERVICE in self.services
        self.rviz_goal_button.setEnabled(idle and has_rviz_reader)
        self.rviz_goal_button.setToolTip(
            '读取 RViz 的 Query Goal State'
            if has_rviz_reader else '请在 RViz 启用「读取实验终点」显示（aubo_thesis_experiments/GoalReader）')
        self.plan_button.setEnabled(idle and self.scene_file.is_file() and len(self.endpoints) == 2
                                    and (PAIRED_SERVICES | {'/nsg/validate_trajectory'}) <= self.services)
        self.method.setEnabled(idle and bool(self.ready))
        ready = idle and self.ready.get(self.method.currentData(), False)
        self.preview_button.setEnabled(ready)
        motion_services = {'/thesis_experiment/snapshot_scene', '/thesis_experiment/retime_on_scene'}
        common_timing = self.pair is not None and (self.pair / 'execution_timing.json').is_file()
        self.execute_button.setEnabled(ready and motion_services <= self.services
                                       and (not common_timing or '/nsg/validate_trajectory' in self.services))
        self.return_button.setEnabled(idle and self.return_source is not None
                                      and (motion_services | {'/nsg/validate_trajectory'}) <= self.services)
        self.open_pair_button.setEnabled(idle)
        can_adjust = (idle and self.pair is not None and all(self.ready.get(method) for method in METHODS)
                      and (motion_services | {'/nsg/validate_trajectory'}) <= self.services)
        self.synchronize_button.setEnabled(can_adjust)
        self.export_button.setEnabled(idle and self.pair is not None)
        self.cancel_button.setEnabled(self.operation == 'execute' and self.busy
                                      and self.process.state() == QProcess.Running)

    def invalidate_pair(self):
        self.pair, self.ready = None, {}
        self.return_source = None
        self.result.clear()
        self.update_controls()

    def scene_edited(self):
        if hasattr(self, 'result'):
            if self.scene_file.exists():
                self.scene_file.unlink()
            self.invalidate_pair()
            self.refresh_boxes()

    def box_rows(self):
        return [[item.text().strip() if item is not None else '' for item in
                 (self.table.item(row, col) for col in range(len(self.columns)))]
                for row in range(self.table.rowCount())]

    def refresh_boxes(self):
        frame = self.frame.text().strip()
        rows = self.box_rows()
        names = Counter(row[0] for row in rows)
        boxes = {}
        for index, row in enumerate(rows):
            if names[row[0]] == 1:
                try:
                    boxes[index] = box_document(frame, [row])['boxes'][0]
                except ValueError:
                    pass
        selected = self.table.selectionModel().selectedRows()
        active = selected[0].row() if selected else -1
        for view in self.box_views:
            view.show_boxes(boxes, active)
        pending = not self.scene_file.is_file()
        if len(boxes) != len(rows):
            note = '请检查盒子名称、坐标和尺寸，图中仅显示有效行。'
        elif pending:
            note = '拖动盒体移动，橙色方块调整尺寸。滚轮缩放，中键拖动平移。应用后用于规划。'
        else:
            note = '盒子已同步。滚轮缩放，中键拖动平移。'
        self.box_note.setText(note)
        self.box_preview_publisher.publish(preview_markers(frame, boxes.items() if pending else (), active))

    def fit_box_views(self):
        for view in self.box_views:
            view.reset_view()

    def move_or_resize_box(self, row, changes):
        values = {col: f'{value:.4f}' for col, value in changes.items()
                  if abs(float(self.table.item(row, col).text()) - value) >= .00005}
        if values:
            blocked = self.table.blockSignals(True)
            for col, value in values.items():
                self.table.item(row, col).setText(value)
            self.table.blockSignals(blocked)
            self.scene_edited()

    def add_box(self):
        row = self.table.rowCount()
        existing = {values[0] for values in self.box_rows()}
        blocked = self.table.blockSignals(True)
        self.table.insertRow(row)
        name = next(str(index) for index in range(1, row + 2) if str(index) not in existing)
        for column, value in enumerate((name, '-0.15', '-0.65', '0.05285', '0.10', '0.08', '0.10', '0')):
            self.table.setItem(row, column, QTableWidgetItem(value))
        self.table.selectRow(row)
        self.table.blockSignals(blocked)
        self.scene_edited()
        self.status.setText('已添加预览盒子，请按实物尺寸和位置调整。')

    def remove_box(self):
        row = self.table.currentRow()
        if row >= 0:
            self.table.removeRow(row)
            self.scene_edited()

    def read_scene(self):
        frame = self.frame.text().strip()
        try:
            box_document(frame, [])
        except ValueError as error:
            self.status.setText(str(error))
            return

        def done(rows):
            blocked = self.table.blockSignals(True)
            self.table.setRowCount(len(rows))
            for row, values in enumerate(rows):
                for col, value in enumerate(values):
                    self.table.setItem(row, col, QTableWidgetItem(value if col == 0 else f'{value:.12g}'))
            if rows:
                self.table.selectRow(0)
            self.table.blockSignals(blocked)
            self.scene_edited()
            self.status.setText(f'已读取 {len(rows)} 个盒子。调整后点击应用。')

        self.run(lambda: read_boxes(frame, self.transforms), done, '正在读取 PlanningScene 中的盒子…')

    def apply_scene(self):
        try:
            document = box_document(self.frame.text().strip(), self.box_rows())
        except ValueError as error:
            self.status.setText(str(error))
            return
        self.scene_edited()

        def done(applied):
            save_json(self.scene_file, applied)
            self.update_controls()
            self.refresh_boxes()
            self.status.setText('已在 {} 中同步并回读 {} 个盒子'.format(
                applied['frame_id'], len(applied['boxes'])))

        self.run(lambda: apply_boxes(document, self.transforms), done, '正在同步 MoveIt 场景…')

    def start_cli(self, operation, arguments, callback, text):
        if not self.cli:
            self.status.setText('找不到 paired_joint_experiment.py，请编译实验包')
            return
        self.operation, self.callback = operation, callback
        self.set_busy(True, text)
        self.process.start(sys.executable, [self.cli, operation, *map(str, arguments)])

    def process_error(self, error):
        if error == QProcess.FailedToStart:
            self.operation = ''
            self.finish(None, None, self.process.errorString())

    def process_finished(self, code, _):
        output = bytes(self.process.readAllStandardOutput()).decode(errors='replace').strip()
        self.operation = ''
        self.finish(self.callback, (code, output), '')

    def capture(self, name):
        destination = self.workspace / (name + '-' + uuid4().hex + '.json')

        def done(result):
            code, output = result
            if code:
                raise RuntimeError(output or '无法记录关节位置')
            self.record_endpoint(name, destination, '实机')
            self.status.setText('已记录 {}（rad）'.format(output))

        self.start_cli('capture', ['--joint-states', self.joint_topic, '--output', destination],
                       done, '正在读取停稳后的关节位置…')

    def record_endpoint(self, name, destination, source):
        self.endpoints[name] = destination
        if name == 'goal':
            self.goal_source = source
        self.endpoint_info.setText('起点{} · 终点{}'.format(
            '已记录' if 'start' in self.endpoints else '待记录',
            f'已记录（{self.goal_source}）' if 'goal' in self.endpoints else '待记录'))
        self.invalidate_pair()

    def capture_rviz_goal(self):
        destination = self.workspace / ('goal-rviz-' + uuid4().hex + '.json')

        def read():
            rospy.wait_for_service(RVIZ_GOAL_SERVICE, timeout=3)
            reply = rospy.ServiceProxy(RVIZ_GOAL_SERVICE, ReadRvizGoal)()
            if not reply.success:
                raise RuntimeError(reply.message)
            q = ordered(reply.goal.name, reply.goal.position)
            save_json(destination, {'joint_names': JOINTS, 'positions_rad': q,
                                    'source': 'rviz_query_goal', 'joint_state': to_dict(reply.goal)})
            return q

        def done(q):
            self.record_endpoint('goal', destination, 'RViz')
            self.status.setText('已记录 RViz 终点（rad）' + str([round(value, 4) for value in q]))

        self.run(read, done, '正在读取 RViz 目标状态…')

    def plan(self):
        target = self.workspace / ('pair-' + uuid4().hex)
        self.invalidate_pair()

        def done(result):
            _, output = result
            if not (target / 'planning_status.json').is_file():
                raise RuntimeError(output or '配对规划未生成结果')
            self.show_pair(target)
            self.status.setText('配对规划已结束')

        args = ['--native-nsg', '--common-duration', '--obstacles', self.scene_file, '--start', self.endpoints['start'],
                '--goal', self.endpoints['goal'], '--output', target, '--first', self.order.currentData()]
        for key, editor in self.scales.items():
            args.extend(('--' + key, editor.value()))
        self.start_cli('plan', args, done, '正在用同一个场景和起终点进行两次规划…')

    def show_pair(self, pair):
        ready = read_json(pair / 'planning_status.json')
        source = last_return_source(pair)
        timing = pair / 'execution_timing.json'
        policy = read_json(timing) if timing.is_file() else {}
        lines = []
        for method in METHODS:
            stats = read_json(pair / method / 'planning_status.json')
            if stats['ready']:
                line = '{} · 规划调用 {:.3f} s · 调用后时间化与复核 {:.3f} s · 关节路径 {:.3f} rad'.format(
                    PLANNERS[method], stats['client_wall_s'], stats['timing_and_audit_wall_s'],
                    stats['planned_joint_length_rad'])
                if 'command_duration_s' in stats:
                    line += ' · 计划执行 {:.3f} s'.format(stats['command_duration_s'])
                if policy.get('policy') == 'common_duration':
                    line += '（统一时长）'
                    tracking = policy.get('nsg_tracking_timing', {})
                    if method == 'nsg' and tracking:
                        line += (' · 跟踪时间化' if tracking['applied'] else ' · 采用基础时间化')
                        if 'wall_s' in tracking:
                            line += ' · 调整与复核 {:.3f} s'.format(tracking['wall_s'])
                elif policy.get('policy') == 'nsg_only_slowdown' and method == 'nsg':
                    line += '（NSG 额外速度 ×{:.2f}）'.format(policy['nsg_speed_scale'])
                lines.append(line)
            else:
                lines.append('{} · {}'.format(PLANNERS[method], stats.get('error', '无可用轨迹')))
        self.pair, self.ready, self.return_source = pair, ready, source
        self.result.setText('\n'.join(lines))
        self.update_controls()

    def open_pair(self):
        try:
            directory = self.directory.value()
        except ValueError as error:
            self.status.setText(str(error))
            return
        file_name, _ = QFileDialog.getOpenFileName(self, '打开已保存配对', str(directory),
                                                  '配对记录 (pair.json)')
        if not file_name:
            return
        saved = Path(file_name).parent
        local = self.workspace / ('pair-' + uuid4().hex)

        def load():
            record = read_json(saved / 'pair.json')
            if record.get('schema_version') != 1:
                raise ValueError('无法识别保存的配对记录版本')
            shutil.copytree(saved, local)
            return record['request']

        def done(request):
            for setting, value in (('velocity', request['max_velocity_scaling_factor']),
                                   ('acceleration', request['max_acceleration_scaling_factor']),
                                   ('planning-time', request['allowed_planning_time'])):
                self.scales[setting].setValue(value)
            self.endpoints.clear()
            self.endpoint_info.setText('已载入记录中的起终点 · 重新规划前请重新记录')
            self.show_pair(local)
            self.status.setText('已打开 {}。现场仍在终点时可点「原路返回起点」。'.format(saved.name))

        self.run(load, done, '正在打开已保存的配对记录…')

    def synchronize(self):
        timing = self.pair / 'execution_timing.json'
        try:
            policy = read_json(timing) if timing.is_file() else None
            baseline = max(execution_duration(policy, method) for method in METHODS) if policy else 0.
        except (OSError, ValueError, KeyError) as error:
            self.status.setText(str(error))
            return
        duration, accepted = QInputDialog.getDouble(
            self, '调整配对执行时长',
            f'共同执行时长下限（秒，0 为自动，当前基准 {baseline:.3f} s）', 0., 0., 1000., 3)
        if accepted:
            target = self.workspace / ('pair-' + uuid4().hex)

            def done(result):
                code, output = result
                if code:
                    raise RuntimeError(output or '调整执行时长失败')
                self.show_pair(target)
                self.status.setText('已生成等时长的新配对。请回到共同起点后再执行。')

            self.start_cli('synchronize', [self.pair, '--minimum-duration', duration, '--output', target],
                           done, '正在统一时长、调整 NSG 时间分配并复核轨迹…')

    def preview(self):
        method = self.method.currentData()
        try:
            data = read_json(self.pair / method / 'timing.json')
            request = read_json(self.pair / 'pair.json')['request']
            trajectory, state = RobotTrajectory(), RobotState()
            fill_message_args(trajectory, [data['trajectory']])
            fill_message_args(state, [request['start_state']])
            self.preview_publisher.publish(DisplayTrajectory(trajectory_start=state, trajectory=[trajectory]))
            self.status.setText('已发布 {} 轨迹预览'.format(PLANNERS[method]))
        except (ValueError, OSError, KeyError, TypeError) as error:
            self.status.setText(str(error))

    def execute(self):
        self.run_motion(self.method.currentData())

    def return_to_start(self):
        if self.return_source is not None:
            self.run_motion(*self.return_source)

    def run_motion(self, method, forward_run=None):
        returning = forward_run is not None
        message = ('将沿 {} 上次完成的轨迹返回起点。请确认机械臂已停稳在终点、现场安全且其他运动入口空闲。'
                   if returning else
                   '将执行 {} 轨迹。请确认已复位到记录的起点、现场安全且其他运动入口空闲。')
        answer = QMessageBox.question(self, '确认实机执行',
                                      message.format(PLANNERS[method]), QMessageBox.Yes | QMessageBox.No,
                                      QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        run_id = 'run-' + uuid4().hex
        pair = self.pair

        def done(result):
            code, output = result
            path = pair / method / ('returns' if returning else 'executions') / run_id / 'execution_status.json'
            status = read_json(path) if path.is_file() else {}
            if code or not status.get('success'):
                raise RuntimeError(status.get('error') or output or '执行失败')
            self.return_source = None if returning else (method, run_id)
            self.update_controls()
            label = '已返回共同起点，可切换算法' if returning else PLANNERS[method] + ' 已执行'
            self.status.setText('{}。反馈采样 {} 点，到位最大误差 {:.4f} rad。'.format(
                label, status['samples'], status['final_error_max_rad']))

        arguments = [pair, method, '--run-id', run_id, '--allow-unpaired',
                     '--joint-states', self.joint_topic, '--controller', self.controller,
                     '--execute-action', self.execute_action]
        if returning:
            arguments.extend(('--return-from', forward_run))
        self.start_cli('execute', arguments, done, '正在复核并原路返回…' if returning else '正在复核并执行所选轨迹…')

    def cancel(self):
        pid = self.process.processId()
        if self.operation == 'execute' and pid:
            try:
                os.kill(pid, signal.SIGINT)
                self.status.setText('已请求停止，正在等待控制器返回…')
            except ProcessLookupError:
                pass

    def export(self):
        try:
            root = self.directory.value()
        except ValueError as error:
            self.status.setText(str(error))
            return
        pair = self.pair

        def copy():
            root.mkdir(parents=True, exist_ok=True)
            destination = root / (pair.name + '-' + uuid4().hex[:8])
            with TemporaryDirectory(prefix='.planning-', dir=str(root)) as directory:
                temporary = Path(directory) / pair.name
                shutil.copytree(pair, temporary)
                temporary.rename(destination)
            return destination

        self.run(copy, lambda path: self.status.setText('已保存 ' + str(path)), '正在导出轨迹与记录…')


class TrajectoryPlotTab(ExperimentTab):
    FORMATS = {'SVG (*.svg)': 'svg', 'PDF (*.pdf)': 'pdf', 'PNG (*.png)': 'png'}
    METRICS = (
        ('规划耗时 (s)', 'planning_wall_s', '.3f'),
        ('指令时长 (s)', 'command_duration_s', '.3f'),
        ('规划路径 (rad)', 'planned_joint_length_rad', '.3f'),
        ('下发路径 (rad)', 'timed_joint_length_rad', '.3f'),
        ('RMS jerk (rad/s³)', 'command_jerk_rms_rad_s3', '.4g'),
        ('关节 RMSE (rad)', 'tracking_rmse_rad', '.4g'),
        ('关节峰值 (rad)', 'tracking_peak_abs_rad', '.4g'),
        ('关节终点误差 (rad)', 'final_error_max_rad', '.4g'),
        ('反馈点数', 'samples', 'd'),
        ('TCP 位置 RMS (mm)', 'tcp_rms_mm', '.2f'),
        ('TCP 位置峰值 (mm)', 'tcp_peak_mm', '.2f'),
    )

    def __init__(self):
        super().__init__()
        self.pair = None
        self.data = None
        self.figure_width_mm = DEFAULT_PLOT_WIDTH_MM
        self.figure_heights_mm = {}
        self.directory = Directory(rospy.get_param('~planning_dir', '~/aubo_experiments/planning'))
        header = QHBoxLayout()
        header.addWidget(QLabel('配对文件夹'))
        header.addWidget(self.directory, 1)
        self.read_button = button('读取数据', self.read_directory, header)
        header.addWidget(QLabel('图形'))
        self.plot_kind = combo(PLOT_TYPES)
        self.plot_kind.currentIndexChanged.connect(self.plot)
        header.addWidget(self.plot_kind)
        self.layout.addLayout(header)
        self.directory.selected.connect(self.read_directory)
        self.directory.path.returnPressed.connect(self.read_directory)
        self.directory.path.textChanged.connect(self.reset_directory)

        self.pair_row = QWidget()
        pairs = QHBoxLayout(self.pair_row)
        pairs.setContentsMargins(0, 0, 0, 0)
        pairs.addWidget(QLabel('配对记录'))
        self.pairs = QComboBox()
        self.pairs.currentIndexChanged.connect(self.read_pair)
        pairs.addWidget(self.pairs, 1)
        self.layout.addWidget(self.pair_row)
        self.pair_row.hide()

        actions = QHBoxLayout()
        self.runs = {}
        for method in METHODS:
            actions.addWidget(QLabel(PLANNERS[method]))
            selector = self.runs[method] = QComboBox()
            selector.currentIndexChanged.connect(self.reset_plot)
            actions.addWidget(selector, 1)
        self.plot_button = button('绘制轨迹', self.plot, actions)
        self.size_button = button('', self.resize_figure, actions)
        self.size_button.setToolTip('设置论文插图的实际宽度和高度')
        self.save_button = button('保存图片…', self.save, actions)
        self.layout.addLayout(actions)
        self.preview = ResultImage()
        body = QSplitter(Qt.Horizontal)
        body.setChildrenCollapsible(False)
        body.addWidget(self.preview)
        panel = QGroupBox('路径与跟踪参数')
        column = QVBoxLayout(panel)
        self.scale_summary = QLabel()
        self.scale_summary.setWordWrap(True)
        column.addWidget(self.scale_summary)
        self.metrics = QTableWidget(len(self.METRICS), 3)
        self.metrics.setHorizontalHeaderLabels(['指标', 'NSG', 'RRT-Connect'])
        self.metrics.verticalHeader().hide()
        self.metrics.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.metrics.setAlternatingRowColors(True)
        self.metrics.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.metrics.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.metrics.horizontalHeader().setSectionResizeMode(2, QHeaderView.ResizeToContents)
        for row, (label, _, _) in enumerate(self.METRICS):
            self.metrics.setItem(row, 0, QTableWidgetItem(label))
        self.metrics.item(0, 0).setToolTip('从发出规划请求到收到规划结果的耗时。')
        self.metrics.item(4, 0).setToolTip('控制器指令样条的关节角加加速度均方根，排除起步过渡。')
        self.metrics.item(5, 0).setToolTip('所有反馈样本和六个关节的角度跟踪误差均方根。')
        self.metrics.item(7, 0).setToolTip('机械臂停稳后，六个关节中最大的终点角度误差。')
        self.metrics.item(9, 0).setToolTip('运动期间，基座系 TCP 三维位置误差范数的均方根。')
        column.addWidget(self.metrics)
        sidebar = QWidget()
        sidebar.setMinimumWidth(412)
        sidebar_layout = QVBoxLayout(sidebar)
        sidebar_layout.setContentsMargins(0, 0, 0, 0)
        sidebar_layout.addWidget(panel)
        sidebar_layout.addStretch()
        body.addWidget(sidebar)
        body.setStretchFactor(0, 1)
        body.setSizes([748, 412])
        self.layout.addWidget(body, 1)
        self.layout.addWidget(self.status)
        self.status.setText('请选择配对数据文件夹，或包含多组配对的导出目录。')
        self.show_metrics({}, {})
        self.update_controls()

    def update_controls(self):
        self.directory.setEnabled(not self.busy)
        self.read_button.setEnabled(not self.busy)
        self.pairs.setEnabled(not self.busy)
        for selector in self.runs.values():
            selector.setEnabled(not self.busy and selector.count() > 1)
        has_runs = any(box.currentData() for box in self.runs.values())
        self.plot_kind.setEnabled(not self.busy and has_runs)
        self.plot_button.setEnabled(not self.busy and has_runs)
        width_mm, height_mm = self.figure_size(self.plot_kind.currentData())
        self.size_button.setText(f'图幅 {width_mm:g} × {height_mm:g} mm…')
        self.size_button.setEnabled(not self.busy)
        self.save_button.setEnabled(not self.busy and self.data is not None)

    def figure_size(self, kind):
        return plot_size_mm(kind, self.figure_width_mm, self.figure_heights_mm.get(kind))

    def resize_figure(self):
        kind = self.plot_kind.currentData()
        width_mm, height_mm = self.figure_size(kind)
        min_height, default_height = PLOT_HEIGHTS_MM[kind]
        dialog = QDialog(self)
        dialog.setWindowTitle('论文图幅')
        layout = QFormLayout(dialog)
        width = QDoubleSpinBox()
        height = QDoubleSpinBox()
        for field, limits, value in ((width, PLOT_WIDTH_RANGE_MM, width_mm),
                                     (height, (min_height, PLOT_MAX_HEIGHT_MM), height_mm)):
            field.setDecimals(1)
            field.setRange(*limits)
            field.setSuffix(' mm')
            field.setValue(value)
        layout.addRow('宽度（所有图）', width)
        layout.addRow('高度（当前图）', height)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        reset = buttons.addButton('恢复默认', QDialogButtonBox.ResetRole)

        def restore_defaults():
            width.setValue(DEFAULT_PLOT_WIDTH_MM)
            height.setValue(default_height)

        reset.clicked.connect(restore_defaults)
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addRow(buttons)
        if dialog.exec_() == QDialog.Accepted and (width.value(), height.value()) != (width_mm, height_mm):
            self.figure_width_mm = width.value()
            self.figure_heights_mm[kind] = height.value()
            self.plot()

    def reset_plot(self):
        self.data = None
        self.preview.image = None
        self.preview.clear()
        self.show_metrics({}, {})
        self.update_controls()

    def show_metrics(self, metrics, request, timing=None):
        if 'max_velocity_scaling_factor' in request and 'max_acceleration_scaling_factor' in request:
            summary = '速度比例 {:.2f}  ·  加速度比例 {:.2f}'.format(
                request['max_velocity_scaling_factor'], request['max_acceleration_scaling_factor'])
            if timing and timing.get('policy') == 'nsg_only_slowdown':
                summary += '\nNSG 额外速度 ×{:.2f}  ·  非等时长'.format(timing['nsg_speed_scale'])
            if timing and timing.get('nsg_tracking_timing', {}).get('applied'):
                summary += '\n等时长 · NSG 跟踪时间化'
            self.scale_summary.setText(summary)
        else:
            self.scale_summary.clear()
        show_tcp = any('tcp_rms_mm' in values for values in metrics.values())
        for row, (_, key, _) in enumerate(self.METRICS):
            self.metrics.setRowHidden(row, key.startswith('tcp_') and not show_tcp)
        self.metrics.setFixedHeight(self.metrics.horizontalHeader().sizeHint().height()
                                    + self.metrics.verticalHeader().length() + 2 * self.metrics.frameWidth())
        for column, method in enumerate(METHODS, 1):
            values = metrics.get(method, {})
            for row, (_, key, spec) in enumerate(self.METRICS):
                value = values.get(key)
                item = QTableWidgetItem('—' if value is None else format(value, spec))
                item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.metrics.setItem(row, column, item)

    def reset_pair(self):
        self.pair = None
        for selector in self.runs.values():
            blocked = selector.blockSignals(True)
            selector.clear()
            selector.blockSignals(blocked)
        self.reset_plot()

    def reset_directory(self):
        blocked = self.pairs.blockSignals(True)
        self.pairs.clear()
        self.pairs.blockSignals(blocked)
        self.pair_row.hide()
        self.reset_pair()

    def read_directory(self):
        if not self.directory.path.text().strip():
            self.status.setText('请填写数据目录。')
            return
        directory = self.directory.value()
        self.reset_directory()

        def done(folders):
            blocked = self.pairs.blockSignals(True)
            for folder in folders:
                self.pairs.addItem(folder.name, str(folder))
            self.pairs.blockSignals(blocked)
            self.pair_row.setVisible(len(folders) > 1)
            self.read_pair()

        self.run(lambda: pair_folders(directory), done, '正在查找配对记录…')

    def read_pair(self):
        self.reset_pair()
        folder = self.pairs.currentData()
        if not folder:
            return
        pair = Path(folder)

        def done(runs):
            self.pair = pair
            for method, selector in self.runs.items():
                blocked = selector.blockSignals(True)
                for run_id, duration in runs[method]:
                    short_id = run_id if len(run_id) <= 16 else run_id[:12] + '…'
                    selector.addItem(f'{duration:.2f} s · {short_id}', run_id)
                    selector.setItemData(selector.count() - 1, run_id, Qt.ToolTipRole)
                selector.addItem('不显示' if runs[method] else '无完整执行记录', None)
                selector.blockSignals(blocked)
            self.plot()

        self.run(lambda: available_runs(pair), done, '正在读取正向执行记录…')

    def plot(self):
        selected = {method: selector.currentData() for method, selector in self.runs.items()
                    if selector.currentData()}
        pair = self.pair
        kind = self.plot_kind.currentData()
        width_mm, height_mm = self.figure_size(kind)
        self.reset_plot()

        def render():
            data = {method: load_run(pair, method, run_id) for method, run_id in selected.items()}
            metrics = {method: trajectory_metrics(pair, method, run_id, data[method])
                       for method, run_id in selected.items()}
            manifest = read_json(pair / 'pair.json')
            request = manifest.get('request', {})
            timing_path = pair / 'execution_timing.json'
            timing = read_json(timing_path) if timing_path.is_file() else None
            if kind == 'tcp_error':
                data = tcp_position_errors(data, manifest.get('robot_config', {}).get('robot_description'))
                for method, rows in data.items():
                    distance = [row['position_error_mm'] for row in rows]
                    metrics[method]['tcp_rms_mm'] = (sum(value**2 for value in distance) / len(distance))**.5
                    metrics[method]['tcp_peak_mm'] = max(distance)
            preview = BytesIO()
            with joint_figure(data, kind=kind, width_mm=width_mm, height_mm=height_mm) as figure:
                figure.savefig(preview, format='png', dpi=180)
            return data, preview.getvalue(), metrics, request, timing

        def done(result):
            data, png, metrics, request, timing = result
            image = QImage.fromData(png)
            if image.isNull():
                raise RuntimeError('无法加载绘图预览')
            self.preview.show_qimage(image)
            self.data = data
            self.show_metrics(metrics, request, timing)
            if kind == 'tcp_error':
                self.status.setText('TCP 误差为同一时刻的三维位置差，基于编码器反馈和正运动学估算。')
            elif kind == 'joint_error':
                self.status.setText('关节位置误差 = 实测关节角 − 同时刻期望关节角。')
            else:
                self.status.setText('  ·  '.join(f'{PLANNERS[method]}：{len(rows)} 点'
                                               for method, rows in data.items()))
            self.update_controls()

        if pair is not None and selected:
            self.run(render, done, '正在绘制' + PLOT_TYPES[kind] + '…')

    def save(self):
        kind = self.plot_kind.currentData()
        width_mm, height_mm = self.figure_size(kind)
        filename, selected_filter = QFileDialog.getSaveFileName(
            self, '保存轨迹图片', str(self.pair / (PLOT_FILES[kind] + '.svg')), ';;'.join(self.FORMATS))
        if not filename:
            return
        path = Path(filename)
        if not path.suffix:
            path = path.with_suffix('.' + self.FORMATS.get(selected_filter, 'svg'))
            if path.exists() and QMessageBox.question(self, '覆盖图片', f'是否覆盖 {path.name}？',
                                                       QMessageBox.Yes | QMessageBox.No,
                                                       QMessageBox.No) != QMessageBox.Yes:
                return
        fmt = path.suffix[1:].lower()
        if fmt not in self.FORMATS.values():
            self.status.setText('请选择 PNG、PDF 或 SVG 格式。')
            return
        data = self.data

        def write():
            with TemporaryDirectory(prefix='.joint-plot-', dir=path.parent) as temp:
                output = Path(temp) / path.name
                with joint_figure(data, kind=kind, width_mm=width_mm, height_mm=height_mm) as figure:
                    figure.savefig(output, format=fmt, dpi=300)
                output.replace(path)
            return path

        self.run(write, lambda output: self.status.setText(f'已保存 {output}'), '正在保存轨迹图片…')


class Workbench(QTabWidget):
    def __init__(self, workspace):
        super().__init__()
        self.setWindowTitle('AUBO 论文实验工作台')
        self.detection = DetectionTab()
        self.planning = PlanningTab(workspace)
        self.trajectory_plot = TrajectoryPlotTab()
        self.addTab(self.detection, '目标检测对比')
        self.addTab(self.planning, '障碍物配对规划')
        self.addTab(self.trajectory_plot, '轨迹可视化')
        if rospy.get_param('~planning_first', False):
            self.setCurrentWidget(self.planning)
        self.resize(1160, 820)

    def closeEvent(self, event):
        if self.detection.busy or self.planning.busy or self.trajectory_plot.busy:
            event.ignore()
        else:
            self.planning.box_preview_publisher.publish(preview_markers('', (), -1))
            event.accept()


def main():
    rospy.init_node('thesis_experiment_workbench', disable_signals=True)
    app = QApplication(rospy.myargv())
    with TemporaryDirectory(prefix='aubo-thesis-workbench-') as directory:
        window = Workbench(Path(directory))
        def shutdown(*_):
            window.planning.cancel()
            if window.planning.process.state() != QProcess.NotRunning:
                window.planning.process.finished.connect(app.quit)
            else:
                app.quit()

        signal.signal(signal.SIGINT, shutdown)
        signal.signal(signal.SIGTERM, shutdown)
        timer = QTimer()
        timer.timeout.connect(lambda: None)
        timer.start(200)
        window.show()
        return app.exec_()
