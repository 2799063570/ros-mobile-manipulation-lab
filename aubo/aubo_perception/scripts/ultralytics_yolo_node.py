#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ROS 图像到 YOLO 检测框；避免在 Conda 推理进程中加载 cv_bridge。"""

from __future__ import annotations

import hashlib
import json
import os
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor, wait
from pathlib import Path

import numpy as np
import rospy
from sensor_msgs.msg import Image

from aubo_perception.image_codec import bgr_to_image_message, image_message_to_bgr
from aubo_perception.msg import YoloDetection, YoloDetectionArray
from aubo_perception.srv import (CompareDetections, CompareDetectionsResponse,
                                 ConfigureDetection, ConfigureDetectionResponse,
                                 SetDetectionModel, SetDetectionModelResponse)


class UltralyticsYoloNode:
    def __init__(self) -> None:
        self.project_path = Path(
            rospy.get_param(
                "~project_path", "/home/zlab/deepL/code/ultralytics-main-modify"
            )
        ).expanduser().resolve()
        self.model_path = Path(
            rospy.get_param("~model_path", str(self.project_path / "weights/GC-yolo.pt"))
        ).expanduser().resolve()
        self.input_mode = rospy.get_param("~input_mode", "topic")
        if self.input_mode not in ("topic", "image", "compare"):
            raise ValueError("input_mode must be topic, image or compare")
        self.confidence = float(rospy.get_param("~confidence", 0.25))
        self.display_confidence = float(rospy.get_param("~display_confidence", max(.25, self.confidence)))
        self.iou = float(rospy.get_param("~iou", 0.70))
        self.image_size = int(rospy.get_param("~image_size", 640))
        self.follow_camera = self.input_mode == "topic" and bool(rospy.get_param("~follow_camera", False))
        self.source_size = None
        self.rect = bool(rospy.get_param("~rect", True))
        self.device = str(rospy.get_param("~device", "cpu"))
        self.max_detections = int(rospy.get_param("~max_detections", 100))
        self.publish_annotated = bool(rospy.get_param("~publish_annotated_image", True)) # 是否发布标注后的图像
        inference_rate = float(rospy.get_param("~inference_rate", 10.0))# 推理频率，单位为Hz
        self.minimum_interval = 0.0 if inference_rate <= 0 else 1.0 / inference_rate
        self.last_inference_time = 0.0
        self.inference_lock = threading.Lock()
        self.processing_fps = 0.0

        if not self.project_path.is_dir():
            raise RuntimeError("YOLO project directory does not exist: {}".format(self.project_path))
        if not self.model_path.is_file():
            raise RuntimeError("YOLO model does not exist: {}".format(self.model_path))
        project_string = str(self.project_path)
        if project_string not in sys.path:
            sys.path.insert(0, project_string)
        os.environ.setdefault("YOLO_CONFIG_DIR", "/tmp/ultralytics_ros")    # 设置YOLO的环境
        from ultralytics import YOLO

        self.load_model = YOLO
        baseline = rospy.get_param("~yolo11n_model_path", "")
        self.paths = {"gc_yolo": self.model_path}
        if baseline:
            self.paths["yolo11n"] = Path(baseline).expanduser().resolve(strict=True)
            if not self.paths["yolo11n"].is_file() or self.paths["yolo11n"] == self.model_path:
                raise ValueError("YOLO11n requires a separate weight file")
        self.active_model = rospy.get_param("~initial_detection_model", "gc_yolo")
        self.models = {}
        self.warmed = set()
        self.compare_count = 0
        self.switch_stamp = rospy.Time(0)
        if self.input_mode == "compare":
            if not baseline:
                raise ValueError("compare mode requires both weight files")
            if not 0 <= self.confidence <= self.display_confidence <= 1:
                raise ValueError("compare confidence must satisfy 0 <= confidence <= display_confidence <= 1")
            self.metadata = {name: {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
                             for name, path in self.paths.items()}
            for name in self.paths:
                self.get_model(name)
            self.compare_service = rospy.Service("~compare", CompareDetections, self.compare)
            self.workers = ThreadPoolExecutor(max_workers=2)
            self.parallel_service = rospy.Service("~compare_parallel", CompareDetections,
                                                  lambda req: self.compare(req, parallel=True))
            self.stats_service = rospy.Service("~compare_stats", CompareDetections,
                                                lambda req: self.compare(req, render=False))
            self.parallel_stats_service = rospy.Service(
                "~compare_parallel_stats", CompareDetections,
                lambda req: self.compare(req, parallel=True, render=False))
            return
        self.model = self.get_model(self.active_model)

        detections_topic = rospy.get_param("~detections_topic", "/yolo/detections")
        annotated_topic = rospy.get_param("~annotated_image_topic", "/yolo/annotated_image")
        image_topic = rospy.get_param("~image_topic", "/camera/color/image_raw")
        self.detections_publisher = rospy.Publisher(
            detections_topic, YoloDetectionArray, queue_size=1, latch=self.input_mode == "image"
        )
        self.annotated_publisher = rospy.Publisher(annotated_topic, Image, queue_size=1, latch=self.input_mode == "image")
        if self.input_mode == "topic":
            if rospy.get_param("~online_detection", False):
                self.configure_service = rospy.Service("~configure_detection", ConfigureDetection, self.configure_detection)
            if baseline:
                self.select_service = rospy.Service("~select_model", SetDetectionModel, self.select_model)
            self.image_subscriber = rospy.Subscriber(
                image_topic, Image, self.image_callback, queue_size=1, buff_size=2**24)
        else:
            # 单张本地图片仅用于 2D 离线检测；零时间戳防止与实时深度错误配对。
            import cv2
            path = Path(rospy.get_param("~image_path", "")).expanduser()
            image = cv2.imread(str(path)) if path.is_file() else None
            if image is None:
                raise ValueError("cannot read image_path: {}".format(path))
            source = Image()
            source.header.frame_id = rospy.get_param("~image_frame", "offline_image")
            self.image_callback(bgr_to_image_message(image, source))
        rospy.loginfo("Ultralytics YOLO input=%s -> %s", self.input_mode, detections_topic)

    def get_model(self, name):
        if name not in self.paths:
            raise ValueError("Unknown detection model: {}".format(name))
        if name not in self.models:
            rospy.loginfo("Loading YOLO model %s on %s", self.paths[name], self.device)
            self.models[name] = self.load_model(str(self.paths[name]))
        return self.models[name]

    def predict(self, model, image):
        return model.predict(
            source=image, conf=self.confidence, iou=self.iou, imgsz=self.image_size,
            rect=self.rect, device=self.device, max_det=self.max_detections, verbose=False,
        )[0]

    def configure_detection(self, request):
        if not 0.0 <= request.confidence <= 1.0:
            return ConfigureDetectionResponse(False, "invalid confidence")
        try:
            with self.inference_lock:
                name = request.model or self.active_model
                model = self.get_model(name)
                rospy.set_param("~confidence", request.confidence)
                self.model, self.active_model = model, name
                self.confidence = request.confidence
                self.switch_stamp = rospy.Time.now()
            return ConfigureDetectionResponse(True, name)
        except Exception as error:
            return ConfigureDetectionResponse(False, str(error))

    def select_model(self, request):
        try:
            with self.inference_lock:
                if request.model != self.active_model:
                    self.model = self.get_model(request.model)
                    self.switch_stamp = rospy.Time.now()
                    self.active_model = request.model
            return SetDetectionModelResponse(True, self.active_model)
        except Exception as error:
            return SetDetectionModelResponse(False, str(error))

    def timed_predict(self, name, image):
        model = self.models[name]
        begin = time.monotonic()
        result = self.predict(model, image)
        return result, (time.monotonic() - begin) * 1000

    def compare(self, request, parallel=False, render=True):
        try:
            image = image_message_to_bgr(request.image)
            response = CompareDetectionsResponse(success=True)
            with self.inference_lock:
                order = list(self.paths)
                if self.compare_count % 2:
                    order.reverse()
                self.compare_count += 1
                for name in order:
                    model = self.get_model(name)
                    shape = (name, image.shape)
                    if shape not in self.warmed:
                        self.predict(model, image)
                        self.warmed.add(shape)
                begin = time.monotonic()
                if parallel:
                    jobs = {name: self.workers.submit(self.timed_predict, name, image) for name in order}
                    # Both predictors must be idle before releasing the lock, even on error.
                    wait(jobs.values())
                    results = {name: job.result() for name, job in jobs.items()}
                else:
                    results = {name: self.timed_predict(name, image) for name in order}
                pair_ms = (time.monotonic() - begin) * 1000
                timings = {}
                for name, (result, timings_ms) in results.items():
                    timings[name] = timings_ms
                    output = YoloDetectionArray(header=request.image.header)
                    self._append_detections(output, result)
                    setattr(response, name, output)
                    if render:
                        boxes = result.obb if result.obb is not None else result.boxes
                        visible = result[boxes.conf >= self.display_confidence] if boxes is not None else result
                        setattr(response, name + "_image", bgr_to_image_message(visible.plot(), request.image))
            response.metadata_json = json.dumps({
                "models": self.metadata, "order": order, "inference_ms": timings,
                "pair_ms": pair_ms, "render": render,
                "display_confidence": self.display_confidence,
                "settings": {"confidence": self.confidence, "nms_iou": self.iou,
                             "image_size": self.image_size, "rect": self.rect,
                             "device": self.device, "max_detections": self.max_detections,
                             **({"parallel": True} if parallel else {})},
            }, allow_nan=False)
            return response
        except Exception as error:
            return CompareDetectionsResponse(success=False, message=str(error))

    @staticmethod
    def _name(result, class_id: int) -> str:
        if isinstance(result.names, dict):
            return str(result.names.get(class_id, class_id))
        if 0 <= class_id < len(result.names):
            return str(result.names[class_id])
        return str(class_id)

    def _new_detection(self, result, row, class_id, confidence, angle=0.0, oriented=False):
        detection = YoloDetection()
        detection.class_id = int(class_id)
        detection.class_name = self._name(result, detection.class_id)
        detection.confidence = float(confidence)
        detection.center_x, detection.center_y = float(row[0]), float(row[1])
        detection.width, detection.height = float(row[2]), float(row[3])
        detection.angle = float(angle)
        detection.orientation_valid = oriented
        return detection

    def _append_detections(self, output: YoloDetectionArray, result) -> None:
        obb = getattr(result, "obb", None)
        if obb is not None and len(obb):
            rows = obb.xywhr.detach().cpu().numpy() # [x_center, y_center, width, height, angle_rad]
            classes = obb.cls.detach().cpu().numpy().astype(np.int32)
            confidences = obb.conf.detach().cpu().numpy()
            for row, class_id, confidence in zip(rows, classes, confidences):
                output.detections.append(
                    self._new_detection(result, row, class_id, confidence, row[4], True)
                )
            return

        boxes = getattr(result, "boxes", None)
        if boxes is None or not len(boxes):
            return
        rows = boxes.xywh.detach().cpu().numpy()
        classes = boxes.cls.detach().cpu().numpy().astype(np.int32)
        confidences = boxes.conf.detach().cpu().numpy()
        for row, class_id, confidence in zip(rows, classes, confidences):
            output.detections.append(
                self._new_detection(result, row, class_id, confidence)
            )

    def image_callback(self, message: Image) -> None:
        # 用单调时钟限制推理频率；非阻塞锁避免多个相机回调并发使用同一模型。
        now = time.monotonic()
        if now - self.last_inference_time < self.minimum_interval:
            return
        if not self.inference_lock.acquire(False):
            return
        self.last_inference_time = now
        processing_started = time.monotonic()
        try:
            if not self.switch_stamp.is_zero() and message.header.stamp <= self.switch_stamp:
                return
            image = image_message_to_bgr(message)
            if self.follow_camera and self.source_size != image.shape[:2]:
                height, width = image.shape[:2]
                self.image_size = max(width, height)
                self.source_size = image.shape[:2]
                rospy.set_param("~image_size", self.image_size)
                rospy.loginfo("YOLO RGB %dx%d, imgsz=%d, rect=%s", width, height, self.image_size, self.rect)
            result = self.predict(self.model, image)
            output = YoloDetectionArray()
            # 保留采集时间，几何节点依此查找深度缓存，不能改成推理完成时间。
            output.header = message.header
            self._append_detections(output, result) # 获取检测结果
            self.detections_publisher.publish(output)
            if self.publish_annotated and (self.input_mode == "image" or self.annotated_publisher.get_num_connections()):
                import cv2

                annotated = result.plot()
                elapsed = max(time.monotonic() - processing_started, 1.0e-9)
                instantaneous_fps = 1.0 / elapsed
                self.processing_fps = (instantaneous_fps if self.processing_fps <= 0.0
                                       else 0.2 * instantaneous_fps + 0.8 * self.processing_fps)
                cv2.putText(annotated, "Inference FPS: {:.1f}".format(self.processing_fps),
                            (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2,
                            cv2.LINE_AA)
                self.annotated_publisher.publish(bgr_to_image_message(annotated, message))
        except Exception as error:
            rospy.logerr_throttle(2.0, "YOLO inference failed: %s", str(error))
            if self.input_mode == "image":
                raise
        finally:
            self.inference_lock.release()


def main() -> None:
    rospy.init_node("ultralytics_yolo")
    try:
        UltralyticsYoloNode()
    except Exception as error:
        rospy.logfatal("Cannot start Ultralytics YOLO: %s", str(error))
        raise
    rospy.spin()


if __name__ == "__main__":
    main()
