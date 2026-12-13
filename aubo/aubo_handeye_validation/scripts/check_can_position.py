#!/usr/bin/env python3
"""Passive fixed-camera coordinate check, relative to the first stable sample."""
import csv
from collections import deque
from datetime import datetime
from pathlib import Path

import numpy as np


class PositionCheck:
    def __init__(self, category, table_z):
        self.category = category
        self.table_z = table_z
        self.samples = deque(maxlen=30)
        self.last_stamp = None
        self.origin = None

    def observe(self, msg, now):
        stamp = msg.header.stamp.to_sec()
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                return
            if stamp - self.last_stamp > 1.0:
                self.samples.clear()
        self.last_stamp = stamp
        matches = [o for o in msg.objects if (o.class_name or o.color) == self.category]
        if (not msg.observation_valid or msg.header.frame_id != 'base_link' or
                msg.sensor_frame != 'camera_color_optical_frame' or len(matches) != 1 or
                not 0 <= now - stamp <= 1.0):
            self.samples.clear()
            return
        obj = matches[0]
        p = obj.pose.position
        sample = np.array([p.x, p.y, p.z + obj.object_height / 2 - self.table_z]) * 1000
        if (not obj.depth_valid or not obj.confidence >= .60 or not obj.object_height > 0 or
                not np.isfinite(sample).all()):
            self.samples.clear()
            return
        self.samples.append(sample)
        if len(self.samples) < self.samples.maxlen:
            return
        data = np.array(self.samples)
        center = np.median(data, axis=0)
        jitter = np.linalg.norm(data[:, :2] - center[:2], axis=1).max()
        # Motion filter only. Low jitter does not imply absolute accuracy.
        if jitter > 5 or np.ptp(data[:, 2]) > 10:
            return
        self.samples.clear()
        if self.origin is None:
            self.origin = center[:2].copy()
        return (*center, *(center[:2]-self.origin), jitter)


def main():
    import rospy
    from aubo_perception.msg import DetectedObjectArray
    rospy.init_node('check_can_position')
    check = PositionCheck(rospy.get_param('~target_class'), rospy.get_param('~table_z'))
    folder = Path(rospy.get_param('~output_dir')).expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / datetime.now().strftime('positions_%Y%m%d_%H%M%S_%f.csv')
    with path.open('x', newline='', encoding='utf-8-sig') as stream:
        writer = csv.writer(stream)
        writer.writerow(('stamp', 'class', 'x_mm', 'y_mm', 'surface_above_table_mm',
                         'dx_from_A_mm', 'dy_from_A_mm', 'max_xy_deviation_mm'))
        stream.flush()
        rospy.loginfo('保持一个 %s 静止，首组 30 帧为 A 点。记录文件 %s', check.category, path)

        def receive(msg):
            first = check.origin is None
            result = check.observe(msg, rospy.Time.now().to_sec())
            if result is None:
                rospy.loginfo_throttle(10, '等待单个静止 %s 的有效深度观测，已收集 %d/30 帧',
                                       check.category, len(check.samples))
                return
            writer.writerow((msg.header.stamp.to_sec(), check.category, *np.round(result, 3)))
            stream.flush()
            rospy.loginfo('%s X %.1f  Y %.1f  表面离桌 %.1f  ΔX %+.1f  ΔY %+.1f  最大平面波动 %.1f mm',
                          '已建立 A 点' if first else '相对 A 点', *result)

        rospy.Subscriber('/sorting/detections', DetectedObjectArray, receive, queue_size=1)
        rospy.spin()


if __name__ == '__main__':
    main()
