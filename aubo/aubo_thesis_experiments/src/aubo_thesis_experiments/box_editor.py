"""Orthographic box editor and RViz draft markers for the planning workbench."""
import math

from python_qt_binding.QtCore import QPointF, QRectF, QSize, Qt, Signal
from python_qt_binding.QtGui import QColor, QPainter, QPen, QPolygonF
from python_qt_binding.QtWidgets import QSizePolicy, QWidget
from visualization_msgs.msg import Marker, MarkerArray

from .box_scene import BOX_PREFIX, collision_object

BOX_PREVIEW_TOPIC = '/thesis_experiment/obstacle_preview'


def preview_markers(frame, boxes, selected):
    # This topic belongs to the workbench. Clear old IDs when rows are removed.
    clear = Marker(action=Marker.DELETEALL)
    clear.header.frame_id = 'base_link'
    markers = [clear]
    for row, box in boxes:
        obj = collision_object(frame, box)
        marker = Marker(header=obj.header, ns='experiment_box_drafts', id=row,
                        type=Marker.CUBE, action=Marker.ADD, pose=obj.pose, frame_locked=True)
        marker.scale.x, marker.scale.y, marker.scale.z = box['size_m']
        marker.color.r, marker.color.g, marker.color.b = (
            (1.0, .65, .16) if row == selected else (.12, .70, .82))
        marker.color.a = .50
        markers.append(marker)
    return MarkerArray(markers=markers)


def outline(box, side):
    x, y, z = box['center_m']
    length, width, height = box['size_m']
    theta = math.radians(box['yaw_deg'])
    cosine, sine = math.cos(theta), math.sin(theta)
    if side:
        half_x = (abs(cosine) * length + abs(sine) * width) / 2
        return [(x - half_x, z - height / 2), (x + half_x, z - height / 2),
                (x + half_x, z + height / 2), (x - half_x, z + height / 2)]
    return [(x + a*cosine - b*sine, y + a*sine + b*cosine)
            for a, b in ((-length/2, -width/2), (length/2, -width/2),
                         (length/2, width/2), (-length/2, width/2))]


class BoxView(QWidget):
    selected = Signal(int)
    edited = Signal(int, dict)

    def __init__(self, side=False):
        super().__init__()
        self.side = side
        self.boxes = {}
        self.active = -1
        self.drag = None
        self.pan = None
        self.manual_view = False
        self.transform = self.fit()
        self.setMinimumHeight(270)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setToolTip('拖动盒体移动位置，拖动橙色方块调整尺寸。滚轮缩放，按住中键或右键拖动平移。')

    def sizeHint(self):
        return QSize(525, 365)

    def show_boxes(self, boxes, active):
        self.boxes, self.active = dict(boxes), active
        self.update()

    def plot_rect(self):
        return QRectF(47, 30, max(1, self.width() - 62), max(1, self.height() - 61))

    def fit(self):
        default_v = (-.2, .85) if self.side else (-1.2, .15)
        points = [point for box in self.boxes.values() for point in outline(box, self.side)]
        xs = [-.60, .60] + [x for x, _ in points]
        vs = list(default_v) + [v for _, v in points]
        x0, x1, v0, v1 = min(xs), max(xs), min(vs), max(vs)
        plot = self.plot_rect()
        scale = min(plot.width() / (x1 - x0 + .08), plot.height() / (v1 - v0 + .08))
        return scale, (x0 + x1)/2, (v0 + v1)/2

    def reset_view(self):
        self.manual_view = False
        self.transform = self.fit()
        self.update()

    def to_screen(self, x, v):
        scale, cx, cv = self.transform
        pixel = self.plot_rect().center()
        return QPointF(pixel.x() + (x - cx)*scale, pixel.y() - (v - cv)*scale)

    def to_world(self, pixel):
        scale, cx, cv = self.transform
        origin = self.plot_rect().center()
        return cx + (pixel.x() - origin.x())/scale, cv - (pixel.y() - origin.y())/scale

    def handle(self, box):
        x, y, z = box['center_m']
        corner = self.to_screen(*self.anchor(box))
        offset = corner - self.to_screen(x, z if self.side else y)
        distance = math.hypot(offset.x(), offset.y())
        return corner + (offset * (16 / distance) if distance else QPointF(0, -16))

    def anchor(self, box):
        if self.side:
            return box['center_m'][0], box['center_m'][2] + box['size_m'][2]/2
        return outline(box, False)[2]

    def polygon(self, box):
        return QPolygonF([self.to_screen(*point) for point in outline(box, self.side)])

    def paintEvent(self, _event):
        if not self.drag and not self.manual_view:
            self.transform = self.fit()
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(self.rect(), QColor('#f5f8fa'))
        painter.setPen(QColor('#31465b'))
        painter.drawText(11, 18, '侧视 X–Z / m' if self.side else '俯视 X–Y / m')
        plot = self.plot_rect()
        x0, v0 = self.to_world(plot.bottomLeft())
        x1, v1 = self.to_world(plot.topRight())
        spacing = 42 / self.transform[0]
        magnitude = 10 ** math.floor(math.log10(spacing))
        step = next(factor * magnitude for factor in (1, 2, 2.5, 5, 10) if factor * magnitude >= spacing)
        metrics = painter.fontMetrics()
        for i in range(math.ceil(x0/step), math.floor(x1/step)+1):
            low, high = self.to_screen(i*step, v0), self.to_screen(i*step, v1)
            painter.setPen(QColor('#a4b7c8') if i == 0 else QColor('#dce6ed'))
            painter.drawLine(low, high)
            painter.setPen(QColor('#506278'))
            label = f'{i*step:g}'
            painter.drawText(low + QPointF(-metrics.horizontalAdvance(label)/2, 16), label)
        for i in range(math.ceil(v0/step), math.floor(v1/step)+1):
            left, right = self.to_screen(x0, i*step), self.to_screen(x1, i*step)
            painter.setPen(QColor('#a4b7c8') if i == 0 else QColor('#dce6ed'))
            painter.drawLine(left, right)
            painter.setPen(QColor('#506278'))
            label = f'{i*step:g}'
            painter.drawText(left + QPointF(-metrics.horizontalAdvance(label)-7, 4), label)
        painter.setClipRect(plot)
        for row in sorted(self.boxes, key=lambda row: row == self.active):
            box = self.boxes[row]
            active = row == self.active
            painter.setPen(QPen(QColor('#a76316' if active else '#087684'), 2))
            painter.setBrush(QColor('#e9b86a' if active else '#8bd1d9'))
            painter.drawPolygon(self.polygon(box))
            x, y, z = box['center_m']
            pos = self.to_screen(x, z if self.side else y)
            painter.setPen(QColor('#1c3347'))
            painter.drawText(pos + QPointF(4, -4), box['id'][len(BOX_PREFIX):])
            if active:
                painter.setBrush(QColor('#e89422'))
                handle = self.handle(box)
                painter.drawLine(self.to_screen(*self.anchor(box)), handle)
                painter.drawRect(int(handle.x())-6, int(handle.y())-6, 12, 12)
        painter.end()

    def mousePressEvent(self, event):
        pixel = event.localPos()
        if self.drag or self.pan or not self.plot_rect().contains(pixel):
            return
        if event.button() in (Qt.MiddleButton, Qt.RightButton):
            self.pan = pixel, self.transform
            self.manual_view = True
            self.setCursor(Qt.ClosedHandCursor)
            return
        if event.button() != Qt.LeftButton:
            return
        row, mode = self.active, 'resize'
        delta = pixel - self.handle(self.boxes[row]) if row in self.boxes else None
        if delta is None or max(abs(delta.x()), abs(delta.y())) > 11:
            mode = 'translate'
            ordered = sorted(self.boxes, key=lambda index: index == self.active, reverse=True)
            row = next((index for index in ordered
                        if self.polygon(self.boxes[index]).containsPoint(pixel, Qt.OddEvenFill)), -1)
        if row >= 0:
            self.drag = row, mode, self.to_world(pixel), self.boxes[row]
            self.selected.emit(row)
            self.setCursor(Qt.SizeAllCursor if mode == 'translate' else Qt.SizeFDiagCursor)

    def mouseMoveEvent(self, event):
        if self.pan:
            origin, (scale, cx, cv) = self.pan
            delta = event.localPos() - origin
            self.transform = scale, cx - delta.x()/scale, cv + delta.y()/scale
            self.update()
            return
        if not self.drag:
            return
        row, mode, (start_x, start_v), box = self.drag
        x, v = self.to_world(event.localPos())
        if (x, v) == (start_x, start_v) and self.boxes.get(row) == box:
            return
        cx, cy, cz = box['center_m']
        dx, dv = x-start_x, v-start_v
        if mode == 'translate':
            changes = {1: cx+dx, 3: cz+dv} if self.side else {1: cx+dx, 2: cy+dv}
        elif self.side:
            changes = {6: max(.005, box['size_m'][2] + 2*dv)}
        else:
            theta = math.radians(box['yaw_deg'])
            length, width, _ = box['size_m']
            changes = {4: max(.005, length + 2*(dx*math.cos(theta) + dv*math.sin(theta))),
                       5: max(.005, width + 2*(-dx*math.sin(theta) + dv*math.cos(theta)))}
        self.edited.emit(row, changes)

    def mouseReleaseEvent(self, event):
        if self.drag and event.button() == Qt.LeftButton:
            self.mouseMoveEvent(event)
            self.drag = None
            self.unsetCursor()
            self.update()
        elif self.pan and event.button() in (Qt.MiddleButton, Qt.RightButton):
            self.mouseMoveEvent(event)
            self.pan = None
            self.unsetCursor()

    def wheelEvent(self, event):
        pixel = event.posF()
        if self.drag or self.pan or not self.plot_rect().contains(pixel):
            event.ignore()
            return
        steps = event.angleDelta().y() / 120 or event.pixelDelta().y() / 60
        if not steps:
            event.ignore()
            return
        x, v = self.to_world(pixel)
        base_scale = self.fit()[0]
        factor = 1.25 ** min(12, max(-12, steps))
        scale = min(16*base_scale, max(.5*base_scale, self.transform[0] * factor))
        offset = pixel - self.plot_rect().center()
        self.transform = scale, x - offset.x()/scale, v + offset.y()/scale
        self.manual_view = True
        self.update()
        event.accept()
