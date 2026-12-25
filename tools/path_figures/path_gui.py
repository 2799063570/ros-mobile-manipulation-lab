"""Interactive offline figure editor for the AUBO path renderer."""

import sys
import json
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

Qt = C.Qt
ROOT = Path(__file__).resolve().parent
SAMPLE = ROOT / "case56046.json"
LIBRARY = Path("E:/motion_planning/motion_planning/outputs/regenerated_paths_gazebo_full")
METHODS = {"rrt_connect": "RRT-Connect", "nsg": "NSG-RRT-Connect"}
STYLE = """
QWidget {font-family: "Microsoft YaHei UI","Microsoft YaHei","Segoe UI"; font-size:13px; color:#243952;}
QMainWindow, #workspace {background:#eef2f6;}
#header, #sidebar, #footer, #scroll, #export {background:white;}
#header {border-bottom:1px solid #dce4eb;}
#footer, #export {border-top:1px solid #dce4eb;}
#title {font-size:18px; font-weight:700; color:#0e2d49;}
#heading {font-size:14px; font-weight:bold; color:#152f49;}
#muted {color:#62768c; font-size:12px;}
#status {color:#0c7668; font-size:12px;}
#separator {background:#e7edf2;}
QPushButton,QComboBox,QSpinBox {background:#ffffff; border:1px solid #ccd7e2; border-radius:5px; padding:5px 9px; min-height:19px;}
QComboBox,QSpinBox {padding-right:14px;}
QComboBox::down-arrow {image:none; width:0px; height:0px;}
QComboBox::drop-down {border:0; width:23px;}
QComboBox QAbstractItemView {background:white; selection-background-color:#e6f1ff; selection-color:#164b91;}
QPushButton:hover,QComboBox:hover,QSpinBox:hover {border-color:#4786c5; background:#f5faff;}
QPushButton:pressed {background:#dbeaff;}
QPushButton:disabled,QSpinBox:disabled,QComboBox:disabled {color:#93a6bb; background:#f1f4f7;}
QPushButton#primary {background:#1266bf;color:white; border:0; font-weight:bold; padding:9px; font-size:14px;}
QPushButton#primary:hover {background:#0e56a4;}
QPushButton#primary:disabled {background:#9cb5ce;}
QPushButton#link {color:#155fa9; border:none;padding:2px;}
QSlider::groove:horizontal {height:4px; background:#dce5ed;border-radius:2px;}
QSlider::sub-page:horizontal {background:#2879c7;border-radius:2px;}
QSlider::handle:horizontal {background:white; border:2px solid #2071be; width:10px; margin:-5px 0;border-radius:7px;}
QSlider::sub-page:horizontal:disabled {background:#bccbd9;}
QSlider::handle:horizontal:disabled {border-color:#bbcbdc;}
QScrollBar:vertical {width:8px; background:#f6f8fa;}
QScrollBar::handle:vertical {background:#c9d6e2; border-radius:4px; min-height:25px;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
QCheckBox {spacing:4px;}
QToolTip {color:#fff;background-color:#20374e;border:none;padding:4px;}
"""


def label(text, name="muted"):
    obj = W.QLabel(text)
    obj.setObjectName(name)
    obj.setTextFormat(Qt.PlainText)
    return obj


def button(text, fn, name=""):
    b = W.QPushButton(text)
    b.setObjectName(name)
    b.clicked.connect(fn)
    b.setCursor(Qt.PointingHandCursor)
    return b


class Choice(W.QComboBox):
    def paintEvent(self, event):
        super().paintEvent(event)
        painter = G.QPainter(self)
        painter.setRenderHint(G.QPainter.Antialiasing)
        painter.setPen(G.QPen(G.QColor("#55728d"), 1.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        x, y = self.width() - 14, self.height() // 2
        painter.drawPolyline(
            G.QPolygon([C.QPoint(x - 4, y - 2), C.QPoint(x, y + 2), C.QPoint(x + 4, y - 2)])
        )
        painter.end()


def combo(items):
    obj = Choice()
    obj.addItems(items)
    obj.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
    return obj


def row(*widgets):
    layout = W.QHBoxLayout()
    layout.setSpacing(8)
    for widget in widgets:
        if widget is None:
            layout.addStretch()
        else:
            layout.addWidget(widget)
    return layout


def section(text):
    line = W.QFrame()
    line.setObjectName("separator")
    line.setFixedHeight(1)
    line.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Fixed)
    return row(label(text, "heading"), line)


def logo():
    icon = G.QPixmap(36, 36)
    icon.fill(Qt.transparent)
    p = G.QPainter(icon)
    p.setRenderHint(G.QPainter.Antialiasing)
    p.setBrush(G.QColor("#1065bb"))
    p.setPen(Qt.NoPen)
    p.drawRoundedRect(0, 0, 36, 36, 9, 9)
    p.setPen(G.QPen(G.QColor("white"), 3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
    p.drawPolyline(G.QPolygon([C.QPoint(7, 27), C.QPoint(14, 11), C.QPoint(26, 17)]))
    for x, y in [(7, 27), (14, 11), (26, 17)]:
        p.drawEllipse(C.QPoint(x, y), 3, 3)
    p.end()
    return icon


class Canvas(W.QWidget):
    rotate = C.pyqtSignal(int, int)

    def __init__(self):
        super().__init__()
        self.pix = G.QPixmap()
        self.message = "正在准备预览…"
        self.anchor = None
        self.setCursor(Qt.OpenHandCursor)
        self.setMinimumSize(280, 210)

    def show_result(self, png=None, message=""):
        self.pix = G.QPixmap()
        if png:
            self.pix.loadFromData(png, "PNG")
        self.message = message
        self.update()

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.SmoothPixmapTransform)
        if self.pix.isNull():
            p.setPen(G.QColor("#46647c"))
            p.drawText(
                self.rect().adjusted(24, 15, -24, -15),
                Qt.AlignCenter | Qt.TextWordWrap,
                self.message,
            )
        else:
            size = self.pix.size().scaled(self.width() - 8, self.height() - 10, Qt.KeepAspectRatio)
            rect = C.QRect(C.QPoint(), size)
            rect.moveCenter(self.rect().center())
            p.fillRect(rect.adjusted(-1, -1, 1, 2), G.QColor("#d5dfe9"))
            p.drawPixmap(rect, self.pix)
        p.end()

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton and not self.pix.isNull():
            self.anchor = e.pos()
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, e):
        if self.anchor is not None:
            d = e.pos() - self.anchor
            self.anchor = e.pos()
            self.rotate.emit(d.x(), d.y())

    def mouseReleaseEvent(self, e):
        self.anchor = None
        self.setCursor(Qt.OpenHandCursor)


class Renderer(C.QObject):
    done = C.pyqtSignal(object, object, str)

    @C.pyqtSlot(object)
    def run(self, args):
        result = None
        error = ""
        try:
            import plot_paths as core

            args.meshes = core.DEFAULT_MESH
            if args.export:
                args.output.mkdir(parents=True, exist_ok=False)
            result = core.draw(args, preview=not args.export)
        except Exception as exc:
            error = str(exc) or type(exc).__name__
            if isinstance(exc, KeyError):
                error = f"缺少字段 {exc}，请确认选择了原始规划文件。"
            elif "waypoints for" in error:
                error = "该路径的路点数量不足，请减少中间姿态。"
            elif "unsuccessful" in error or "not ready" in error:
                error = "当前算法没有成功的规划结果。请切换算法或更换算例。"
            elif isinstance(exc, PermissionError):
                error = "无法读写文件，请检查文件占用及目录权限。" + error
        finally:
            if "plot_paths" in sys.modules:
                sys.modules["plot_paths"].plt.close("all")
            self.done.emit(args, result, error)


class Window(W.QMainWindow):
    render = C.pyqtSignal(object)

    def __init__(self, source=SAMPLE):
        super().__init__()
        self.setWindowTitle("路径规划绘图  ·  AUBO-i5")
        self.setWindowIcon(G.QIcon(logo()))
        self.resize(1260, 836)
        self.setMinimumSize(850, 560)
        self.setAcceptDrops(True)
        self.source = source
        self.folder = ROOT / "figures"
        self.last_folder = None
        self.busy = False
        self.exporting = False
        self.revision = 0
        self.ready = -1
        self.timer = C.QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.timeout.connect(self.refresh)
        self.thread = C.QThread(self)
        self.worker = Renderer()
        self.worker.moveToThread(self.thread)
        self.render.connect(self.worker.run)
        self.worker.done.connect(self.finished)
        self.thread.finished.connect(self.worker.deleteLater)
        self.build()
        self.thread.start()
        self.load_source(source)

    def eventFilter(self, obj, event):
        if event.type() == C.QEvent.Wheel and isinstance(obj, (W.QComboBox, W.QSlider, W.QSpinBox)):
            event.ignore()
            return True
        return super().eventFilter(obj, event)

    def build(self):
        root = W.QWidget()
        self.setCentralWidget(root)
        layout = W.QVBoxLayout(root)
        layout.setSpacing(0)
        layout.setContentsMargins(0, 0, 0, 0)
        self.header = W.QFrame()
        self.header.setObjectName("header")
        mark = label("")
        mark.setPixmap(logo())
        self.file_label = label("", "heading")
        self.file_label.setMinimumWidth(60)
        self.file_label.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Fixed)
        self.prev = button("‹", lambda: self.step(-1))
        self.next = button("›", lambda: self.step(1))
        self.prev.setToolTip("同一目录的上一个算例")
        self.next.setToolTip("同一目录的下一个算例")
        head = row(
            mark,
            label("路径规划绘图", "title"),
            label("AUBO-i5"),
            None,
            self.prev,
            self.file_label,
            self.next,
            button("打开 JSON", self.browse),
            button("E5 目录", self.browse_pair),
            button("示例", lambda: self.load_source(SAMPLE)),
        )
        head.setStretch(3, 1)
        head.setStretch(5, 5)
        head.setContentsMargins(20, 14, 20, 14)
        self.header.setLayout(head)
        layout.addWidget(self.header)
        body = W.QHBoxLayout()
        body.setSpacing(0)
        layout.addLayout(body, 1)
        self.sidebar = W.QFrame()
        self.sidebar.setObjectName("sidebar")
        self.sidebar.setFixedWidth(314)
        body.addWidget(self.sidebar)
        side = W.QVBoxLayout(self.sidebar)
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(0)
        scroll = W.QScrollArea()
        scroll.setFrameShape(W.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setWidgetResizable(True)
        settings = W.QWidget()
        settings.setObjectName("scroll")
        scroll.setWidget(settings)
        side.addWidget(scroll)
        self.controls = W.QVBoxLayout(settings)
        self.controls.setContentsMargins(20, 16, 20, 15)
        self.controls.setSpacing(10)
        add = self.controls.addLayout
        add(section("图形设置"))
        self.method = combo(["双算法对比", "RRT-Connect", "NSG-RRT-Connect"])
        self.mode = combo(["多姿态叠加", "仅起始姿态", "三帧分图"])
        self.lang = combo(["中文", "English"])
        self.focus = combo(["路径局部", "完整场景"])
        add(row(label("规划算法"), self.method))
        add(row(label("姿态显示"), self.mode))
        self.mid = self.slider("中间姿态", 1, 8, 2, " 个")
        self.opacity = self.slider("姿态深浅", 15, 100, 69, "%")
        self.contrast = self.slider("场景深浅", 10, 100, 70, "%")
        self.controls.addSpacing(4)
        add(section("视角与范围"))
        self.azim = self.slider("方位角", -180, 180, 38, "°")
        self.elev = self.slider("仰角", -90, 90, 60, "°")
        add(
            row(
                button("默认", lambda: self.angle(38, 60)),
                button("俯视", lambda: self.angle(-90, 90)),
                button("正视", lambda: self.angle(-90, 0)),
                button("侧视", lambda: self.angle(0, 0)),
            )
        )
        add(row(self.focus, self.lang))
        self.controls.addSpacing(4)
        add(section("导出设置"))
        self.dpi = combo(["150 dpi", "300 dpi", "600 dpi"])
        self.dpi.setCurrentIndex(2)
        add(row(label("分辨率"), self.dpi))
        self.formats = {k: W.QCheckBox(k.upper()) for k in ("png", "pdf", "svg", "tiff")}
        for k, obj in self.formats.items():
            obj.setChecked(k != "tiff")
            obj.toggled.connect(self.update_export)
        add(row(*self.formats.values()))
        self.folder_label = label("")
        self.folder_label.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Fixed)
        self.set_folder(self.folder)
        add(row(self.folder_label, button("更改目录", self.choose_folder, "link")))
        self.opacity.setToolTip("调节蓝灰色中间姿态的不透明度")
        self.contrast.setToolTip("降低障碍物和底面的对比度，突出路径")
        self.mid.setToolTip("按末端累计路径长度等分，取最接近的原始路点")
        self.mode.setToolTip("三帧分图使用单算法，分别显示起点、路径中间和终点")
        for obj in settings.findChildren(W.QWidget):
            if isinstance(obj, (W.QComboBox, W.QSlider, W.QSpinBox)):
                obj.installEventFilter(self)
        self.controls.addStretch()
        export = W.QFrame()
        export.setObjectName("export")
        self.save = button("导出论文图片", self.export, "primary")
        box = W.QVBoxLayout(export)
        box.setContentsMargins(18, 12, 18, 14)
        box.addWidget(self.save)
        side.addWidget(export)
        work = W.QFrame()
        work.setObjectName("workspace")
        body.addWidget(work, 1)
        right = W.QVBoxLayout(work)
        right.setContentsMargins(20, 12, 20, 12)
        right.setSpacing(8)
        self.status = label("正在准备", "status")
        self.refresh_btn = button("刷新预览", self.schedule)
        right.addLayout(
            row(
                label("图形预览", "heading"),
                self.status,
                None,
                label("拖动图片调视角"),
                self.refresh_btn,
            )
        )
        self.canvas = Canvas()
        self.canvas.rotate.connect(self.rotate)
        right.addWidget(self.canvas, 1)
        self.info = label("")
        self.info.setAlignment(Qt.AlignCenter)
        self.info.setWordWrap(True)
        right.addWidget(self.info)
        footer = W.QFrame()
        footer.setObjectName("footer")
        self.notice = label("预览使用较低分辨率，导出时按所选分辨率重新绘制。")
        self.notice.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Fixed)
        self.open_btn = button("打开输出目录", self.open_folder, "link")
        footer_box = row(self.notice, self.open_btn)
        footer_box.setContentsMargins(20, 5, 20, 5)
        footer_box.setStretch(0, 1)
        footer.setLayout(footer_box)
        layout.addWidget(footer)
        self.method.currentIndexChanged.connect(self.sync_mode)
        self.mode.currentIndexChanged.connect(self.sync_mode)
        self.focus.currentIndexChanged.connect(self.schedule)
        self.lang.currentIndexChanged.connect(self.schedule)

    def slider(self, text, lo, hi, value, suffix):
        slider = W.QSlider(Qt.Horizontal)
        slider.setRange(lo, hi)
        slider.setValue(value)
        spin = W.QSpinBox()
        spin.setButtonSymbols(W.QAbstractSpinBox.NoButtons)
        spin.setAlignment(Qt.AlignCenter)
        spin.setRange(lo, hi)
        spin.setSuffix(suffix)
        spin.setValue(value)
        spin.setFixedWidth(70)
        spin.setKeyboardTracking(False)
        title = label(text)
        title.setFixedWidth(54)
        self.controls.addLayout(row(title, slider, spin))
        spin.valueChanged.connect(slider.setValue)
        slider.valueChanged.connect(spin.setValue)
        slider.valueChanged.connect(self.schedule)
        slider.enabled_pair = lambda flag: (spin.setEnabled(flag), slider.setEnabled(flag))
        return slider

    def sync_mode(self):
        if self.mode.currentIndex() == 2 and self.method.currentIndex() == 0:
            if self.sender() is self.method:
                self.mode.setCurrentIndex(0)
            else:
                self.method.setCurrentIndex(2)
        on = self.mode.currentIndex() == 0
        self.mid.enabled_pair(on)
        self.opacity.enabled_pair(on)
        self.schedule()

    def rotate(self, x, y):
        self.angle((self.azim.value() + x + 180) % 360 - 180, self.elev.value() + y)

    def angle(self, a, e):
        self.azim.setValue(a)
        self.elev.setValue(e)

    def browse(self):
        folder = self.source.parent
        if self.source == SAMPLE and (LIBRARY / "compare_hard100").is_dir():
            folder = LIBRARY / "compare_hard100"
        path = W.QFileDialog.getOpenFileName(
            self, "选择原始规划结果", str(folder), "规划数据 (*.json)"
        )[0]
        if path:
            self.load_source(Path(path))

    def browse_pair(self):
        path = W.QFileDialog.getExistingDirectory(
            self, "选择包含 pair.json 的 E5 目录", str(self.source.parent)
        )
        if path:
            self.load_source(Path(path))

    def dragEnterEvent(self, event):
        if (
            not self.exporting
            and event.mimeData().hasUrls()
            and event.mimeData().urls()[0].isLocalFile()
        ):
            event.acceptProposedAction()

    def dropEvent(self, event):
        if not self.exporting:
            self.load_source(Path(event.mimeData().urls()[0].toLocalFile()))

    def step(self, delta):
        self.load_source(self.siblings[self.position + delta])

    def load_source(self, path):
        if path.name == "pair.json":
            path = path.parent
        self.source = path
        self.file_label.setToolTip(str(path))
        self.file_label.setText(path.name)
        self.siblings = [path]
        self.position = 0
        self.prev.setEnabled(False)
        self.next.setEnabled(False)
        try:
            if path.is_dir():
                source = path / "pair.json"
                status = json.loads((path / "planning_status.json").read_text(encoding="utf-8-sig"))
                available = [k for k in METHODS if status.get(k)]
            else:
                source = path
                self.siblings = sorted(path.parent.glob("*.json"))
                self.position = self.siblings.index(path)
                self.prev.setEnabled(self.position > 0)
                self.next.setEnabled(self.position + 1 < len(self.siblings))
            data = json.loads(source.read_text(encoding="utf-8-sig"))
            if not path.is_dir():
                available = []
                for prefix in ("", "comparison_"):
                    if data.get(prefix + "success") is True:
                        key = data.get(prefix + "planner")
                        available.append("nsg" if key in ("skeleton", "ours_skeleton") else key)
            available = [k for k in METHODS if k in available]
            self.method.setToolTip("单条成功路径只支持单算法显示")
            for i, key in enumerate([None, *METHODS]):
                self.method.model().item(i).setEnabled(
                    len(available) == 2 if i == 0 else key in available
                )
            if len(available) == 1:
                self.method.setCurrentIndex(list(METHODS).index(available[0]) + 1)
            elif len(available) == 2 and self.mode.currentIndex() != 2:
                self.method.setCurrentIndex(0)
            elif not available:
                raise ValueError("没有可用的成功路径，请选择原始规划 JSON 或有效的 E5 目录。")
        except (OSError, ValueError, KeyError, AttributeError, TypeError) as exc:
            self.timer.stop()
            self.revision += 1
            self.invalid = True
            self.failure(str(exc))
            return
        self.invalid = False
        self.canvas.show_result(message="正在读取算例…")
        self.sync_mode()

    def set_folder(self, path):
        self.folder = path
        self.folder_label.setText(
            self.folder_label.fontMetrics().elidedText(str(path), Qt.ElideMiddle, 170)
        )
        self.folder_label.setToolTip(str(path))

    def choose_folder(self):
        path = W.QFileDialog.getExistingDirectory(self, "选择导出目录", str(self.folder))
        if path:
            self.set_folder(Path(path))
            self.last_folder = None

    def open_folder(self):
        folder = self.last_folder or self.folder
        if not folder.exists():
            folder = folder.parent
        G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(folder)))

    def schedule(self):
        if getattr(self, "invalid", False):
            if self.sender() is self.refresh_btn:
                self.load_source(self.source)
            return
        if self.exporting:
            return
        self.revision += 1
        self.info.clear()
        self.status.setText("正在更新…")
        self.update_export()
        self.timer.start(240)

    def refresh(self):
        if not self.busy and not self.invalid:
            self.submit(False)

    def update_export(self):
        self.save.setEnabled(
            not self.busy
            and self.ready == self.revision
            and any(box.isChecked() for box in self.formats.values())
        )

    def export(self):
        if self.save.isEnabled():
            self.submit(True)

    def submit(self, export):
        self.busy = True
        self.exporting = export
        self.update_export()
        if export:
            self.header.setEnabled(False)
            self.sidebar.setEnabled(False)
            self.canvas.setEnabled(False)
            self.refresh_btn.setEnabled(False)
            self.save.setText("正在导出…")
        self.status.setText("正在导出…" if export else "渲染中…")
        self.notice.setText(
            "将保留已有图片，本次导出写入新文件夹。"
            if export
            else "预览使用较低分辨率，导出时按所选分辨率重新绘制。"
        )
        job = SimpleNamespace(
            source=self.source,
            method=[None, *METHODS][self.method.currentIndex()],
            mode="sequence" if self.mode.currentIndex() == 2 else "compare",
            intermediate=self.mid.value() if self.mode.currentIndex() == 0 else 0,
            opacity=self.opacity.value() / 100,
            contrast=self.contrast.value() / 100,
            azim=self.azim.value(),
            elev=self.elev.value(),
            lang=["zh", "en"][self.lang.currentIndex()],
            focus=self.focus.currentIndex() == 0,
            dpi=int(self.dpi.currentText().split()[0]) if export else 180,
            formats=[key for key, box in self.formats.items() if box.isChecked()],
            output=self.folder / datetime.now().strftime("%Y%m%d_%H%M%S_%f"),
            export=export,
            revision=self.revision,
            quiet=True,
        )
        self.render.emit(job)

    def failure(self, message):
        self.ready = -1
        self.canvas.show_result(message="无法生成预览\n\n" + message)
        self.status.setText("请检查输入")
        self.info.clear()
        self.notice.setText("请选择有效的规划记录，或点击“示例”恢复。")
        self.update_export()

    def finished(self, job, result, error):
        self.busy = False
        self.exporting = False
        if job.export:
            self.header.setEnabled(True)
            self.sidebar.setEnabled(True)
            self.canvas.setEnabled(True)
            self.refresh_btn.setEnabled(True)
            self.save.setText("导出论文图片")
            if error:
                self.status.setText("导出失败")
                self.notice.setText(error)
                W.QMessageBox.warning(self, "导出失败", error)
            else:
                self.status.setText("已导出")
                self.last_folder = job.output
                self.notice.setText("已保存  " + str(job.output))
                self.notice.setToolTip(str(job.output))
        elif self.invalid:
            return
        elif job.revision != self.revision:
            if not self.timer.isActive():
                self.timer.start(1)
        elif error:
            self.failure(error)
        else:
            png, case, counts, nobs = result
            self.canvas.show_result(png)
            self.info.setText(
                "   ·   ".join(
                    [f"算例 {case}"]
                    + [f"{METHODS[k]}  {n} 个路点" for k, n in counts.items()]
                    + [f"{nobs} 个场景物体"]
                )
            )
            self.ready = job.revision
            self.status.setText("已更新")
        self.update_export()

    def closeEvent(self, event):
        if self.exporting:
            self.notice.setText("正在写入文件，请等待导出完成后关闭。")
            event.ignore()
            return
        self.timer.stop()
        self.thread.quit()
        self.thread.wait()
        event.accept()


def app():
    W.QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    W.QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
    instance = W.QApplication(sys.argv[:1])
    instance.setStyle("Fusion")
    instance.setStyleSheet(STYLE)
    return instance


if __name__ == "__main__":
    application = app()
    window = Window(Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else SAMPLE)
    screen = application.primaryScreen().availableGeometry()
    window.resize(min(1260, int(screen.width() * 0.95)), min(836, int(screen.height() * 0.92)))
    window.show()
    sys.exit(application.exec_())
