"""Reuse the workbench's confirmation, RViz preview, cancel and paired CLI."""
import signal
from pathlib import Path
from tempfile import TemporaryDirectory

import rospy
from .box_editor import preview_markers
from .box_scene import BOX_PREFIX
from .paired_joints import METHODS, read_json
from .replay import digest
from .replay_review import append_note, run_folder, schedule_for
from .replay_ui import C, W, Signal, ReviewWindow, label
from .workbench import PLANNERS, PlanningTab


class ScheduledPlanning(PlanningTab):
    state_changed = Signal(bool)
    record_changed = Signal()

    def __init__(self, workspace):
        self.trial = self.root = self.target = None
        self.previewed = False
        super().__init__(workspace)
        for view in self.box_views:
            view.setMinimumHeight(125)
        self.banner = label('在试次页选择一条记录，点击「载入所选试次」。', 'summary')
        self.layout.insertWidget(0, self.banner)
        self.directory.path.setReadOnly(True)
        for button in self.directory.findChildren(W.QPushButton):
            button.hide()
        for button in (self.open_pair_button, self.export_button, self.synchronize_button,
                       self.shorten_button):
            button.hide()
        self.execute_button.setText('确认执行并记录')
        self.execute_button.setObjectName('primary')
        self.cancel_button.setObjectName('danger')
        self.cancel_button.setToolTip('向执行进程发送停止请求，不能代替现场急停')
        self.update_controls()

    def reset_trial(self):
        self.trial = self.root = self.target = None
        self.endpoints.clear()
        if self.scene_file.exists():
            self.scene_file.unlink()
        self.table.setRowCount(0)
        self.refresh_boxes()
        self.endpoint_info.setText('起点待记录 · 终点待记录')
        self.previewed = False
        self.invalidate_pair()
        self.banner.setText('在试次页选择一条记录，点击「载入所选试次」。')

    def bind(self, root, item, fingerprint):
        self.reset_trial()
        if digest(root / 'schedule.csv') != fingerprint or item not in schedule_for(root):
            raise ValueError('清单已变化，请刷新批次')
        self.root, self.trial, self.fingerprint = root, item, fingerprint
        self.target = root / item['pair_id']
        self.directory.path.setText(str(root))
        self.method.setCurrentIndex(self.method.findData(item['method']))
        self.banner.setText('{}   /   第 {} 次   /   {}   /   {}     ·     执行前须在 RViz 预览'.format(
            item['pair_id'], item['repeat'], PLANNERS[item['method']], item['run_id']))
        if self.target.exists():
            try:
                pair = read_json(self.target/'pair.json')
                if pair['pair_id'] != self.target.name or pair['use_sim_time'] is not False:
                    raise ValueError('保存的配对编号或时钟与实机批次不符')
                for key, field in [('velocity', 'max_velocity_scaling_factor'),
                                   ('acceleration', 'max_acceleration_scaling_factor'),
                                   ('planning-time', 'allowed_planning_time')]:
                    self.scales[key].setValue(pair['request'][field])
                boxes_file = self.target / 'experiment_boxes.json'
                if boxes_file.is_file():
                    scene = read_json(boxes_file)
                    self.frame.setText(scene.get('source_frame_id', scene['frame_id']))
                    self.table.setRowCount(len(scene['boxes']))
                    for i, box in enumerate(scene['boxes']):
                        values = (box['id'][len(BOX_PREFIX):], *box['center_m'], *box['size_m'], box['yaw_deg'])
                        for col, value in enumerate(values):
                            self.table.setItem(i, col, W.QTableWidgetItem(str(value)))
                    self.refresh_boxes()
                    self.box_preview_publisher.publish(preview_markers('', (), -1))
                self.box_note.setText('已保存的实验盒子，仅供核对。现场碰撞场景由执行程序重新检查。'
                                      if boxes_file.is_file() else '未保存实验盒子清单，请在 RViz 核对完整场景。')
                coords = lambda q: '  '.join(f'{v:.3f}' for v in q)
                self.endpoint_info.setText('起点  ' + coords(pair['start_rad']) +
                                           '\n终点  ' + coords(pair['goal_rad']) + '  rad')
                self.show_pair(self.target)
                self.status.setText('已载入保存的配对。请核对工位场景及 RViz 预览。已有试次不能覆盖。')
            except Exception:
                self.reset_trial()
                raise
        else:
            self.status.setText('先核对并应用现场场景，记录起点和终点，检查比例后进行配对规划。')
        self.update_controls()

    def set_busy(self, active, text=''):
        super().set_busy(active, text)
        self.state_changed.emit(active)

    def update_controls(self):
        super().update_controls()
        self.method.setEnabled(False)
        fixed = self.target is None or self.target.exists()
        self.plan_button.setEnabled(self.plan_button.isEnabled() and not fixed)
        if fixed:
            # Saved pairs are immutable. All preview/execute/return controls are outside this widget.
            self.controls.setEnabled(False)
        self.execute_button.setEnabled(bool(
            self.execute_button.isEnabled() and self.trial and self.previewed
            and self.pair == self.target and all(self.ready.get(m) for m in METHODS)
            and not run_folder(self.root, self.trial).exists()))

    def plan(self):
        if self.target is not None and not self.target.exists():
            self.previewed = False
            super().plan(target=self.target)

    def preview(self):
        self.previewed = False
        fingerprint = super().preview()
        if not fingerprint:
            self.update_controls()
            return
        if self.preview_publisher.get_num_connections() <= 0:
            self.status.setText('预览未确认。请检查 RViz 订阅及轨迹文件后重试。')
        else:
            self.previewed = fingerprint
        self.update_controls()

    def execute(self):
        if self.busy or not self.trial or not self.execute_button.isEnabled():
            return
        try:
            if (self.trial not in schedule_for(self.root) or
                    digest(self.root/'schedule.csv') != self.fingerprint or
                    self.pair != self.target or run_folder(self.root, self.trial).exists() or
                    self.previewed != digest(self.target / self.trial['method'] / 'timing.json')):
                raise ValueError('清单或记录已变化，请重新载入')
            self.run_motion(self.trial['method'], trial_id=self.trial['run_id'], preview_sha256=self.previewed)
        except (OSError, ValueError) as exc:
            self.previewed = False
            self.update_controls()
            self.status.setText(str(exc))

    def process_finished(self, code, status):
        motion = self.operation == 'execute'
        operation = self.operation
        returning = '--return-from' in self.process.arguments()
        if motion:
            self.previewed = False
        super().process_finished(code, status)
        if code and operation in ('execute', 'plan') and self.trial:
            action = 'return' if returning else operation
            try:
                append_note(self.root, self.trial, f'{action} (exit {code})  {self.status.text()}')
            except OSError as exc:
                self.status.setText(self.status.text() + '  日志追加失败 ' + str(exc))
        if motion or (code and operation == 'plan'):
            self.record_changed.emit()


def run():
    rospy.init_node('thesis_experiment_workbench', disable_signals=True)
    app = W.QApplication(rospy.myargv())
    home = Path(rospy.get_param('~planning_dir', '~/aubo_experiments/replay')).expanduser()
    # Only endpoint snapshots and the box editor scratch file live in temporary space.
    with TemporaryDirectory(prefix='e5-setup-') as tmp:
        motion = ScheduledPlanning(Path(tmp))
        window = ReviewWindow(home, motion)

        def shutdown(*_):
            if motion.process.state() != C.QProcess.NotRunning:
                motion.cancel()
                motion.process.finished.connect(app.quit)
            elif window.busy or motion.busy:
                C.QTimer.singleShot(300, shutdown)
            else:
                app.quit()

        signal.signal(signal.SIGINT, shutdown)
        signal.signal(signal.SIGTERM, shutdown)
        timer = C.QTimer()
        timer.timeout.connect(lambda: None)
        timer.start(200)
        window.show()
        try:
            return app.exec_()
        finally:
            motion.box_preview_publisher.publish(preview_markers('', (), -1))
