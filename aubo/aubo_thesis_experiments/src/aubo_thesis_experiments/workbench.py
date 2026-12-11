"""Qt workbench for the paired detection and real-workcell planning experiments."""
import json
import os
from pathlib import Path
import shutil
import signal
import sys
from tempfile import TemporaryDirectory
from threading import Thread
from uuid import uuid4

from genpy.message import fill_message_args
from moveit_msgs.msg import DisplayTrajectory, RobotState, RobotTrajectory
from python_qt_binding.QtCore import QProcess, QTimer, Qt, Signal
from python_qt_binding.QtGui import QImage, QPixmap
from python_qt_binding.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout, QGroupBox,
    QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMessageBox, QPushButton, QSizePolicy,
    QTabWidget, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)
import roslib.packages
import rospy
from sensor_msgs.msg import Image
from tf import TransformListener

from aubo_perception.image_codec import image_message_to_bgr
from aubo_perception.srv import CompareDetections
from .box_scene import apply_boxes, box_document
from .detection_experiment import MODELS, save_capture
from .paired_joints import METHODS, read_json, save_json
from .ros_codec import to_dict

PLANNERS = {'nsg': 'NSG-RRT-Connect', 'rrt_connect': 'RRT-Connect'}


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
        self.image = QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0], QImage.Format_RGB888).copy()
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

    def __init__(self, workspace):
        super().__init__()
        self.workspace = workspace
        self.scene_file = workspace / 'boxes.json'
        self.pair = None
        self.endpoints = {}
        self.ready = {}
        self.operation = ''
        self.callback = None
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

        self.controls = QWidget()
        form = QFormLayout(self.controls)
        self.layout.addWidget(self.controls)
        self.directory = Directory(rospy.get_param('~planning_dir', '~/aubo_experiments/planning'))
        form.addRow('保存目录', self.directory)
        self.frame = QLineEdit(rospy.get_param('~planning_frame', 'base_link'))
        form.addRow('盒子坐标系', self.frame)
        self.table = QTableWidget(0, len(self.columns))
        self.table.setHorizontalHeaderLabels(self.columns)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        form.addRow('盒子障碍物', self.table)
        self.frame.textChanged.connect(self.scene_edited)
        self.table.itemChanged.connect(self.scene_edited)
        scene_actions = QHBoxLayout()
        button('添加盒子', self.add_box, scene_actions)
        button('删除选中行', self.remove_box, scene_actions)
        button('应用到 PlanningScene', self.apply_scene, scene_actions)
        form.addRow(scene_actions)
        endpoints = QHBoxLayout()
        self.capture_buttons = {}
        for key, label in (('start', '起点'), ('goal', '终点')):
            self.capture_buttons[key] = button('记录' + label, lambda checked=False, name=key: self.capture(name), endpoints)
        self.endpoint_info = QLabel('将机械臂停在指定姿态后记录关节位置')
        endpoints.addWidget(self.endpoint_info, 1)
        form.addRow('六轴起终点', endpoints)
        self.scales = {}
        settings = QHBoxLayout()
        for key, label, low, high, initial in (
            ('velocity', '速度比例', .01, 1., .1), ('acceleration', '加速度比例', .01, 1., .1),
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
        self.export_button = button('保存规划与执行记录', self.export, comparison)
        self.layout.addLayout(comparison)
        self.result = QLabel()
        self.result.setWordWrap(True)
        self.result.setTextFormat(Qt.PlainText)
        self.layout.addWidget(self.result)
        commands = QHBoxLayout()
        self.cancel_button = button('请求停止执行', self.cancel, commands)
        self.layout.addLayout(commands)
        self.layout.addWidget(self.status)
        self.status.setText('测量并摆放实物盒子后同步场景。空表应用后可做无实验盒子的对照。')
        self.update_controls()

    def update_controls(self):
        idle = not self.busy
        self.controls.setEnabled(idle)
        self.plan_button.setEnabled(idle and self.scene_file.is_file() and len(self.endpoints) == 2)
        self.method.setEnabled(idle and bool(self.ready))
        ready = idle and self.ready.get(self.method.currentData(), False)
        self.preview_button.setEnabled(ready)
        self.execute_button.setEnabled(ready)
        self.export_button.setEnabled(idle and self.pair is not None)
        self.cancel_button.setEnabled(self.operation == 'execute' and self.busy
                                      and self.process.state() == QProcess.Running)

    def invalidate_pair(self):
        self.pair, self.ready = None, {}
        self.result.clear()
        self.update_controls()

    def scene_edited(self):
        if hasattr(self, 'result'):
            if self.scene_file.exists():
                self.scene_file.unlink()
            self.invalidate_pair()

    def add_box(self):
        row = self.table.rowCount()
        self.table.insertRow(row)
        existing = {self.table.item(index, 0).text() for index in range(row)}
        name = next(str(index) for index in range(1, row + 2) if str(index) not in existing)
        for column, value in enumerate((name, '', '', '', '', '', '', '0')):
            self.table.setItem(row, column, QTableWidgetItem(value))

    def remove_box(self):
        row = self.table.currentRow()
        if row >= 0:
            self.table.removeRow(row)
            self.scene_edited()

    def apply_scene(self):
        rows = [[self.table.item(row, col).text().strip() for col in range(len(self.columns))]
                for row in range(self.table.rowCount())]
        try:
            document = box_document(self.frame.text().strip(), rows)
        except ValueError as error:
            self.status.setText(str(error))
            return
        self.scene_edited()

        def done(applied):
            save_json(self.scene_file, applied)
            self.update_controls()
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
            self.endpoints[name] = destination
            self.endpoint_info.setText('起点 {} · 终点 {}'.format(
                '已记录' if 'start' in self.endpoints else '待记录',
                '已记录' if 'goal' in self.endpoints else '待记录'))
            self.invalidate_pair()
            self.status.setText('已记录 {}（rad）'.format(output))

        self.start_cli('capture', ['--joint-states', self.joint_topic, '--output', destination],
                       done, '正在读取停稳后的关节位置…')

    def plan(self):
        target = self.workspace / ('pair-' + uuid4().hex)
        self.invalidate_pair()

        def done(result):
            _, output = result
            if not (target / 'planning_status.json').is_file():
                raise RuntimeError(output or '配对规划未生成结果')
            self.pair = target
            self.ready = read_json(target / 'planning_status.json')
            lines = []
            for method in METHODS:
                stats = read_json(target / method / 'planning_status.json')
                if stats['ready']:
                    lines.append('{} · {:.3f} s · 关节路径 {:.3f} rad'.format(
                        PLANNERS[method], stats['client_wall_s'], stats['planned_joint_length_rad']))
                else:
                    lines.append('{} · {}'.format(PLANNERS[method], stats.get('error', '无可用轨迹')))
            self.result.setText('\n'.join(lines))
            self.status.setText('配对规划已结束')
            self.update_controls()

        args = ['--native-nsg', '--obstacles', self.scene_file, '--start', self.endpoints['start'],
                '--goal', self.endpoints['goal'], '--output', target, '--first', self.order.currentData()]
        for key, editor in self.scales.items():
            args.extend(('--' + key, editor.value()))
        self.start_cli('plan', args, done, '正在用同一个场景和起终点进行两次规划…')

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
        method = self.method.currentData()
        answer = QMessageBox.question(self, '确认实机执行',
            '将执行 {} 轨迹。请确认已复位到记录的起点、现场安全且其他运动入口空闲。'.format(PLANNERS[method]),
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer != QMessageBox.Yes:
            return
        run_id = 'run-' + uuid4().hex
        pair = self.pair

        def done(result):
            code, output = result
            path = pair / method / 'executions' / run_id / 'execution_status.json'
            status = read_json(path) if path.is_file() else {}
            if code or not status.get('success'):
                raise RuntimeError(status.get('error') or output or '执行失败')
            self.status.setText('{} 已执行。反馈采样 {} 点，终点最大误差 {:.4f} rad。'.format(
                PLANNERS[method], status['samples'], status['final_error_max_rad']))

        self.start_cli('execute', [pair, method, '--run-id', run_id, '--allow-unpaired',
                                   '--joint-states', self.joint_topic, '--controller', self.controller,
                                   '--execute-action', self.execute_action], done, '正在复核并执行所选轨迹…')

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


class Workbench(QTabWidget):
    def __init__(self, workspace):
        super().__init__()
        self.setWindowTitle('AUBO 论文实验工作台')
        self.detection = DetectionTab()
        self.planning = PlanningTab(workspace)
        self.addTab(self.detection, '目标检测对比')
        self.addTab(self.planning, '障碍物配对规划')
        self.resize(1160, 740)

    def closeEvent(self, event):
        if self.detection.busy or self.planning.busy:
            event.ignore()
        else:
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
