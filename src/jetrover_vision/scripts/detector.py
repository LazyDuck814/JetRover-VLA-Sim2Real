#!/usr/bin/env python3
"""Latest-frame YOLO inference; never publishes motion commands."""
from collections import deque
from pathlib import Path
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
import json
import queue
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from geometry import (InsufficientDepth, offset_surface_xy, register_depth, rigid_transform,
                      sample_aligned_depth, sample_target, track_box)
from landmark_map import LandmarkMap, TrashboxTracker


def default_model_path():
    try:
        share = Path(get_package_share_directory('jetrover_vision'))
    except PackageNotFoundError:
        # Direct source execution before colcon build; explicit ROS parameters
        # still override this default during declare_parameter.
        share = Path(__file__).resolve().parents[1]
    return str(share / 'weights' / 'best.pt')


def stamp_seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def offer_latest(pending, item):
    try:
        pending.get_nowait()
    except queue.Empty:
        pass
    pending.put_nowait(item)


def detection_status(frame, label, detection, use_depth):
    status = dict(frame, target=label, found=detection is not None, class_name=None, class_id=None,
                  box=None, confidence=None, depth_valid=False, base_valid=False,
                  target_xyz_camera=None, target_xyz_base=None, reason='no_detection')
    if detection is not None:
        box, confidence, class_id = detection
        status.update(box=box, confidence=confidence, class_id=class_id, class_name=label,
                      reason=('stale_observation' if frame['stale'] else
                              'depth_pending' if use_depth else 'depth_disabled'))
    return status


class Detector(Node):
    def __init__(self):
        super().__init__('jetrover_detector')
        defaults = {
            'model_path': default_model_path(),
            'target_class': 'redblock', 'device': 'cpu', 'confidence': 0.30,
            'imgsz': 640, 'max_inference_hz': 10.0,
            'rgb_topic': '/camera/color/image_raw',
            'depth_topic': '/camera/depth/image_raw',
            'color_info_topic': '/camera/color/camera_info',
            'depth_info_topic': '/camera/depth/camera_info',
            'base_frame': 'base_link', 'use_depth': True,
            'sync_slop_sec': 0.05, 'max_observation_age_sec': 0.5,
            'depth_wait_wall_sec': 0.75,
            'min_depth_m': 0.2, 'max_depth_m': 2.5,
            'min_depth_pixels': 3, 'depth_roi_half_size': 0,
            'depth_use_detection_box': False, 'depth_use_grasp_roi': False, 'jpeg_quality': 80,
            'depth_failure_path': '',
            'pause_after_approach': False,
            'trashbox_class': 'trashbox', 'map_frame': 'map',
            'trashbox_confirm_sec': 3.0, 'trashbox_max_gap_sec': 0.75,
            'trashbox_position_tolerance_m': 0.25, 'trashbox_map_path': '',
            'trashbox_center_offset_m': 0.0,
            'object_confirm_sec': .15, 'map_require_full_box': False,
            'map_collectibles': False,
            'collection_classes': ['redblock', 'blueblock', 'greenblock', 'blacklego', 'whitelego', 'yellowlego'],
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.p = {key: self.get_parameter(key).value for key in defaults}
        self.depth_tracks = {} if self.get_parameter('use_sim_time').value and self.p['depth_use_grasp_roi'] else None
        if self.p['max_inference_hz'] <= 0 or self.p['sync_slop_sec'] < 0 or self.p['depth_wait_wall_sec'] < 0:
            raise ValueError('Invalid inference rate or synchronization tolerance')
        if not np.isfinite(self.p['trashbox_center_offset_m']) or self.p['trashbox_center_offset_m'] < 0:
            raise ValueError('trashbox_center_offset_m must be finite and nonnegative')
        path = Path(self.p['model_path']).expanduser()
        if not path.is_file():
            raise FileNotFoundError(f'Model not found: {path}')
        from ultralytics import YOLO
        self.model = YOLO(str(path))
        names = self.model.names
        names = dict(enumerate(names)) if isinstance(names, list) else names
        target = self.p['target_class'].strip().lower()
        self.trashbox_class = self.p['trashbox_class'].strip().lower()
        self.class_ids = [int(i) for i, name in names.items() if str(name).strip().lower() == target]
        self.trashbox_ids = [int(i) for i, name in names.items()
                             if self.trashbox_class and str(name).strip().lower() == self.trashbox_class]
        self.predict_class_ids = sorted(set(self.class_ids + self.trashbox_ids))
        self.class_names = {int(i): str(name).strip().lower() for i, name in names.items()}
        if self.p['map_collectibles']:
            required = {*self.p['collection_classes'], self.trashbox_class}
            if missing := required - set(self.class_names.values()):
                raise ValueError(f'Collection checkpoint missing labels: {sorted(missing)}')
            self.predict_class_ids = sorted(i for i, name in self.class_names.items() if name in required)
        if not self.predict_class_ids:
            raise ValueError(f'Target {target!r} missing from model classes: {names}')
        if not self.class_ids:
            self.get_logger().warning(f'Target {target!r} missing; only {self.trashbox_class!r} will be detected')
        self.bridge = CvBridge()
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.lock = threading.Lock()
        self.pending = queue.Queue(maxsize=1)
        self.localization_pending = queue.Queue(maxsize=1)
        self.preview_pending = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.depths = deque(maxlen=30)
        self.infos = {}
        self.last_rgb_stamp = None
        self.generation = 0
        self.inference_paused = False
        self.last_rgb_wall = None
        self.started = time.monotonic()
        self.last_depth_dump = -float('inf')
        self.trashbox_tracker = TrashboxTracker(self.p['trashbox_confirm_sec'], self.p['trashbox_max_gap_sec'],
                                                self.p['trashbox_position_tolerance_m'])
        self.trashbox_confirmed = False
        self.status_pub = self.create_publisher(String, '/vision/target_status', 5)
        landmark_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.trashbox_map_pub = self.create_publisher(PoseArray, '/vision/trashbox_map', landmark_qos)
        self.trashbox_marker_pub = self.create_publisher(Marker, '/vision/trashbox_marker', landmark_qos)
        if self.p['map_collectibles']:
            unique = self.class_names.values() if self.get_parameter('use_sim_time').value else ()
            self.landmarks = LandmarkMap(self.trashbox_class, self.p['trashbox_confirm_sec'],
                                         self.p['trashbox_max_gap_sec'], self.p['trashbox_position_tolerance_m'],
                                         unique, self.p['object_confirm_sec'])
            self.collection_pub = self.create_publisher(String, '/vision/collection_observations', 1)
            self.landmark_markers = self.create_publisher(MarkerArray, '/vision/collection_markers', landmark_qos)
            self.publish_landmark_markers(self.get_clock().now().to_msg(), [])
        self.publish_trashbox_map(self.get_clock().now().to_msg(), None)
        self.image_pub = self.create_publisher(Image, '/vision/image_result', 2)
        self.jpeg_pub = self.create_publisher(CompressedImage, '/vision/image_result/compressed', 2)
        self.camera_point_pub = self.create_publisher(
            PointStamped, '/vision/target_point_camera', 5)
        self.base_point_pub = self.create_publisher(PointStamped, '/vision/target_point_base', 5)
        if self.p['pause_after_approach']:
            self.create_subscription(String, '/mission/state', self.mission_callback,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Image, self.p['rgb_topic'],
                                 self.rgb_callback, qos_profile_sensor_data)
        self.create_subscription(Image, self.p['depth_topic'],
                                 self.depth_callback, qos_profile_sensor_data)
        for key, topic in [('color', self.p['color_info_topic']), ('depth', self.p['depth_info_topic'])]:
            self.create_subscription(CameraInfo, topic,
                                     lambda msg, key=key: self.info_callback(key, msg), qos_profile_sensor_data)
        self.create_timer(5.0, self.watchdog)
        self.worker = threading.Thread(target=self.process_loop, daemon=True)
        self.worker.start()
        self.depth_worker = threading.Thread(target=self.localization_loop, daemon=True)
        self.depth_worker.start()
        self.preview_worker = threading.Thread(target=self.preview_loop, daemon=True)
        self.preview_worker.start()
        self.get_logger().info(f'Loaded {path}; classes={names}; device={self.p["device"]}; '
                               f'imgsz={self.p["imgsz"]}; confidence={self.p["confidence"]}')

    def mission_callback(self, msg):
        try:
            state = json.loads(msg.data)['state']
        except (ValueError, TypeError, KeyError):
            return
        paused = state in ('GRASPING', 'SETTING_CARRY_POSE', 'CARRYING_HOME',
                           'REQUESTING_HOME', 'RETURNING_HOME',
                           'DONE', 'FAILED', 'RECOVERY_REQUIRED')
        with self.lock:
            if paused == self.inference_paused:
                return
            self.inference_paused = paused
            self.generation += 1  # Discard results from work already in flight.
            self.depths.clear()
            for pending in (self.pending, self.localization_pending, self.preview_pending):
                while True:
                    try:
                        pending.get_nowait()
                    except queue.Empty:
                        break
        self.get_logger().info('YOLO inference paused' if paused else 'YOLO inference resumed')

    def info_callback(self, key, msg):
        with self.lock:
            self.infos[key] = msg

    def depth_callback(self, msg):
        with self.lock:
            if not self.inference_paused:
                self.depths.append(msg)

    def rgb_callback(self, msg):
        stamp = stamp_seconds(msg)
        with self.lock:
            if self.inference_paused:
                return
            if self.last_rgb_stamp is not None and stamp < self.last_rgb_stamp:
                self.generation += 1
                self.depths.clear()  # Timeline reset: do not reuse previous episode observations.
                self.infos.clear()
                self.trashbox_tracker.reset()
                if self.p.get('map_collectibles'):
                    self.landmarks.reset()
                    self.publish_landmark_markers(msg.header.stamp, [])
                if self.trashbox_confirmed:
                    self.publish_trashbox_map(msg.header.stamp, None)
            self.last_rgb_stamp = stamp
            self.last_rgb_wall = time.monotonic()
            generation = self.generation
        offer_latest(self.pending, (generation, msg))

    def watchdog(self):
        if self.inference_paused:
            return
        age = time.monotonic() - (self.last_rgb_wall or self.started)
        if age > 5:
            self.get_logger().warning(f'No new RGB for {age:.1f}s: check Play, ROS_DOMAIN_ID and topic')

    def matrix(self, target, source, stamp, deadline=0.):
        if not target or not source:
            raise ValueError('Image/CameraInfo frame_id is empty')
        if target == source:
            return np.eye(4)
        when = Time.from_msg(stamp)
        while True:
            try:
                tr = self.tf.lookup_transform(target, source, when).transform
                break
            except TransformException:
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self.stop.wait(min(.005, remaining)):
                    raise
        return rigid_transform([tr.translation.x, tr.translation.y, tr.translation.z],
                               [tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])

    def process_loop(self):
        next_run = 0.0
        while not self.stop.is_set():
            if self.stop.wait(max(0, next_run - time.monotonic())):
                break
            try:
                generation, msg = self.pending.get(timeout=0.2)
            except queue.Empty:
                continue
            next_run = time.monotonic() + 1 / self.p['max_inference_hz']
            try:
                self.process(generation, msg)
            except Exception as exc:
                if self.stop.is_set() or not rclpy.ok():
                    break
                self.get_logger().error(f'Inference failed: {exc}')

    def process(self, generation, msg):
        with self.lock:
            if self.inference_paused or generation != self.generation:
                return
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        result = self.model.predict(image, conf=self.p['confidence'],
                                    classes=self.predict_class_ids, imgsz=self.p['imgsz'],
                                    device=self.p['device'], verbose=False)[0]
        age = (self.get_clock().now().nanoseconds * 1e-9) - stamp_seconds(msg)
        with self.lock:
            reset = generation != self.generation
        if reset:
            return
        stale = age < -self.p['sync_slop_sec'] or age > self.p['max_observation_age_sec']
        frame = {
            'stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec},
            'frame_id': msg.header.frame_id, 'base_frame': self.p['base_frame'],
            'width': msg.width, 'height': msg.height,
            'stale': bool(stale), 'age_sec': float(age),
        }
        collection = self.p.get('map_collectibles')
        target_box, trashbox, scan = None, None, []
        if result.boxes is not None and len(result.boxes):
            boxes = result.boxes
            ids = boxes.cls.cpu().numpy()
            scores = boxes.conf.cpu().numpy()
            target_box = self.best_detection(boxes, ids, scores, self.class_ids)
            trashbox = self.best_detection(boxes, ids, scores, self.trashbox_ids)
            if collection:
                scan = list(zip(boxes.xyxy.cpu().tolist(), scores.tolist(), ids.astype(int).tolist()))
        status = detection_status(frame, self.p['target_class'], target_box, self.p['use_depth'])
        if collection:
            status['trashbox_visible'] = trashbox is not None
        with self.lock:
            if generation != self.generation:
                return
        offer_latest(self.localization_pending, (generation, msg, image.shape[:2], status, trashbox, scan))
        if self.image_pub.get_subscription_count() or self.jpeg_pub.get_subscription_count():
            detections = []
            if collection:
                detections = [(box, confidence, self.class_names[class_id])
                              for box, confidence, class_id in scan]
            elif status['box'] is not None:
                detections = [(status['box'], status['confidence'], self.p['target_class'])]
            offer_latest(self.preview_pending, (generation, msg.header, image, detections))

    @staticmethod
    def best_detection(boxes, ids, scores, allowed):
        if not allowed:
            return None
        matches = np.flatnonzero(np.isin(ids, allowed))
        if not matches.size:
            return None
        index = int(matches[np.argmax(scores[matches])])
        return boxes.xyxy[index].cpu().numpy().tolist(), float(scores[index]), int(ids[index])

    def preview_loop(self):
        while not self.stop.is_set() and rclpy.ok():
            try:
                generation, header, image, detections = self.preview_pending.get(timeout=.2)
            except queue.Empty:
                continue
            with self.lock:
                if generation != self.generation:
                    continue
            try:
                self.publish_preview(header, image, detections)
            except Exception as exc:
                if not self.stop.is_set() and rclpy.ok():
                    self.get_logger().warning(f'Preview failed: {exc}')

    def publish_preview(self, header, image, detections):
        raw = self.image_pub.get_subscription_count()
        compressed_count = self.jpeg_pub.get_subscription_count()
        if not (raw or compressed_count):
            return
        annotated = image.copy() if detections else image
        height, width = image.shape[:2]
        font = cv2.FONT_HERSHEY_SIMPLEX
        for box, confidence, class_name in detections:
            x1, y1, x2, y2 = map(round, box)
            color = (0, 0, 255)  # Red in the preview's BGR encoding.
            cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 3)
            label = f'{class_name} {confidence:.2f}'
            (text_width, text_height), baseline = cv2.getTextSize(label, font, .8, 2)
            left = max(0, min(x1, width - text_width - 8))
            label_height = text_height + baseline + 8
            top = max(0, min(y1 - label_height, height - label_height))
            cv2.rectangle(annotated, (left, top), (left + text_width + 8, top + label_height), (24, 24, 24), -1)
            cv2.putText(annotated, label, (left + 4, top + text_height + 4),
                        font, .8, (255, 255, 255), 2, cv2.LINE_AA)
        if raw:
            output = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            output.header = header
            self.image_pub.publish(output)
        if compressed_count:
            ok, jpeg = cv2.imencode(
                '.jpg', annotated, [cv2.IMWRITE_JPEG_QUALITY, self.p['jpeg_quality']])
            if ok:
                compressed = CompressedImage()
                compressed.header = header
                compressed.format = 'bgr8; jpeg compressed bgr8'
                compressed.data = jpeg.tobytes()
                self.jpeg_pub.publish(compressed)

    def localization_loop(self):
        while not self.stop.is_set():
            try:
                generation, msg, shape, status, trashbox, scan = self.localization_pending.get(timeout=.2)
            except queue.Empty:
                continue
            try:
                with self.lock:
                    if generation != self.generation:
                        continue
                age = self.get_clock().now().nanoseconds * 1e-9 - stamp_seconds(msg)
                fresh = -self.p['sync_slop_sec'] <= age <= self.p['max_observation_age_sec']
                # One wall-time budget shared by Depth, TF and all boxes in this RGB frame.
                context = {'deadline': time.monotonic() + self.p['depth_wait_wall_sec']} if scan else None
                if status['found'] and self.p['use_depth'] and fresh:
                    self.localize(msg, shape, status['box'], status, context=context)
                self.mark_age(msg, status)
                output = String()
                output.data = json.dumps(status, allow_nan=False)
                with self.lock:
                    if generation != self.generation:
                        continue
                    self.status_pub.publish(output)
                if self.p.get('map_collectibles'):
                    self.localize_collection(generation, msg, shape, status, scan if fresh else [], context)
                elif trashbox is not None and self.p['use_depth'] and fresh:
                    self.localize_trashbox(generation, msg, shape, trashbox[0])
            except Exception as exc:
                if not self.stop.is_set() and rclpy.ok():
                    self.get_logger().error(f'Localization failed: {exc}')

    def mark_age(self, rgb, status):
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp_seconds(rgb)
        status['age_sec'] = age
        if not -self.p['sync_slop_sec'] <= age <= self.p['max_observation_age_sec']:
            status.update(stale=True, depth_valid=False, base_valid=False,
                          target_xyz_camera=None, target_xyz_base=None, reason='stale_observation')

    def localize(self, rgb, shape, box, status, *, landmark=False, collection=False, context=None):
        try:
            # Accept a buffered frame already within the synchronization tolerance.
            deadline = (context['deadline'] if context is not None else
                        time.monotonic() + self.p['depth_wait_wall_sec'])
            rgb_stamp = stamp_seconds(rgb)
            if context is None or 'frame' not in context:
                while True:
                    with self.lock:
                        infos, depths = dict(self.infos), list(self.depths)
                    if (depths and 'color' in infos and 'depth' in infos and
                            min(abs(stamp_seconds(d) - rgb_stamp) for d in depths) <= self.p['sync_slop_sec'] + 1e-6):
                        break
                    remaining = deadline - time.monotonic()
                    if remaining <= 0 or self.stop.wait(min(.005, remaining)):
                        break
                if set(infos) != {'color', 'depth'} or not depths:
                    raise ValueError('Waiting for depth image and both CameraInfo topics')
                depth_msg, depth_image, delta = self.select_depth_frame(depths, rgb_stamp, status)
                if context is not None:
                    context['frame'] = depth_msg, depth_image, delta, infos
            else:
                depth_msg, depth_image, delta, infos = context['frame']
            status['depth_stamp_ns'] = depth_msg.header.stamp.sec * \
                10**9 + depth_msg.header.stamp.nanosec
            status['depth_stamp_delta_sec'] = delta
            if box is None:
                if depth_msg.header.frame_id != rgb.header.frame_id or depth_image.shape != shape:
                    return
                depth_m = depth_image * .001 if depth_msg.encoding == '16UC1' else depth_image
                box = track_box(depth_m, status['box'], status['previous_z'])
                if box is None:
                    return
                status.update(box=box, found=True)
            point, count = self.sample_frame(rgb, depth_msg, depth_image, infos, shape, box, status,
                                             landmark=landmark)
            status.update(depth_valid=True, target_xyz_camera=point.tolist(),
                          valid_depth_pixels=count, reason='camera_point_only')
            if landmark and not collection:
                to_map = self.matrix(self.p['map_frame'], rgb.header.frame_id, rgb.header.stamp, deadline)
                point_map = to_map[:3, :3] @ point + to_map[:3, 3]
                status['target_xyz_map'] = offset_surface_xy(
                    point_map, to_map[:3, 3], self.p['trashbox_center_offset_m'])
                return
            if not collection:
                self.publish_point(self.camera_point_pub, rgb.header, point)
            if context is None or 'to_base' not in context:
                to_base = self.matrix(self.p['base_frame'], rgb.header.frame_id, rgb.header.stamp, deadline)
                if context is not None:
                    context['to_base'] = to_base
            else:
                to_base = context['to_base']
            point_base = to_base[:3, :3] @ point + to_base[:3, 3]
            # Isaac base_link is 119 mm above the floor, the bin rim is 140 mm.
            if (landmark and collection and self.depth_tracks is not None
                    and point_base[0] < .55 and point_base[2] > .05):
                status.update(depth_valid=False, base_valid=False,
                              reason=f'point above bin rim: base_z={point_base[2]:.3f}')
                return
            # Waiting/TF work may make a formerly fresh observation stale.
            age = self.get_clock().now().nanoseconds * 1e-9 - rgb_stamp
            status['age_sec'] = float(age)
            if age < -self.p['sync_slop_sec'] or age > self.p['max_observation_age_sec']:
                status['stale'] = True
                raise ValueError('Observation became stale during depth localization')
            status.update(base_valid=True, target_xyz_base=point_base.tolist(), reason='ok')
            if not collection:
                self.publish_point(self.base_point_pub, rgb.header, point_base, self.p['base_frame'])
        except Exception as exc:
            status['reason'] = str(exc)

    def localize_collection(self, generation, msg, shape, selected, scan, context):
        header = msg.header
        stamp = header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        to_map = None
        if scan and self.p['use_depth'] and stamp_ns > 0:
            try:
                to_map = self.matrix(self.p['map_frame'], self.p['base_frame'], stamp, context['deadline'])
            except TransformException:
                pass
        detections, visible = [], []
        bin_view = None
        bin_reason = 'trashbox not detected'
        bin_map_reason = None
        seen_labels = set()
        frame = {key: selected[key] for key in ('stamp', 'frame_id', 'base_frame', 'width', 'height', 'stale', 'age_sec')}
        for box, confidence, class_id in sorted(scan, key=lambda row: -row[1])[:16]:
            label = self.class_names[class_id]
            if label in self.landmarks.unique_labels:
                if label in seen_labels:
                    continue
                seen_labels.add(label)
            if class_id == selected['class_id'] and box == selected['box']:
                observation = dict(selected)
            else:
                observation = detection_status(frame, label, (box, confidence, class_id), self.p['use_depth'])
                if self.p['use_depth'] and (to_map is not None or label == self.trashbox_class
                                            or label in self.p['collection_classes']):
                    self.localize(msg, shape, box, observation, landmark=label == self.trashbox_class,
                                  collection=True, context=context)
            self.mark_age(msg, observation)
            if label == self.trashbox_class:
                bin_reason = observation.get('reason') or 'invalid bin depth'
            if (label == self.trashbox_class and bin_view is None and not observation['stale']
                    and observation['base_valid'] and observation['depth_valid']):
                bin_view = observation
                bin_map_reason = 'missing_map_tf' if to_map is None else 'unconfirmed'
            if not observation['stale'] and label in self.p['collection_classes']:
                visible.append(observation)
            if to_map is not None and not observation['stale'] and observation['base_valid']:
                if self.p.get('map_require_full_box'):
                    h, w = shape
                    x1, y1, x2, y2 = box
                    if not (1 <= x1 < x2 <= w - 1 and 1 <= y1 < y2 < h):
                        if label == self.trashbox_class:
                            bin_map_reason = 'outside_bin_map_window'
                        continue
                point = to_map[:3, :3] @ observation['target_xyz_base'] + to_map[:3, 3]
                if label == self.trashbox_class and self.p['trashbox_center_offset_m']:
                    camera_base = context['to_base'][:3, 3]
                    camera_map = to_map[:3, :3] @ camera_base + to_map[:3, 3]
                    point = offset_surface_xy(point, camera_map, self.p['trashbox_center_offset_m'])
                detections.append((observation, tuple(point)))
        tracked = []
        if self.depth_tracks and not frame['stale']:
            for label, (epoch, seed_ns, previous) in list(self.depth_tracks.items()):
                if epoch != generation or not 0 < stamp_ns - seed_ns <= 1_500_000_000:
                    del self.depth_tracks[label]
                    continue
                is_bin = label == self.trashbox_class
                if (is_bin and bin_view is not None) or any(v['class_name'] == label for v in visible):
                    continue
                candidate = dict(frame, class_name=label, landmark_id=previous.get('landmark_id'),
                                 found=False, depth_valid=False, base_valid=False, source='depth_track',
                                 box=previous['box'], previous_z=previous['target_xyz_camera'][2])
                self.localize(msg, shape, None, candidate, landmark=is_bin, collection=True, context=context)
                self.mark_age(msg, candidate)
                if is_bin and not candidate['depth_valid']:
                    bin_reason = candidate.get('reason') or bin_reason
                if (candidate['depth_valid'] and not candidate['stale']
                        and candidate['depth_stamp_ns'] > previous['depth_stamp_ns']):
                    if is_bin:
                        if not candidate['base_valid']:
                            bin_reason = candidate.get('reason', 'missing base transform')
                            continue
                        x, y, _ = candidate['target_xyz_base']
                        px, py, _ = previous['target_xyz_base']
                        if abs(x - px) > .065 or abs(y - py) > .025:
                            bin_reason = 'bin depth discontinuity'
                            continue
                        bin_view = candidate
                    else:
                        tracked.append(candidate)
                    self.depth_tracks[label] = generation, seed_ns, candidate
        with self.lock:
            if generation != self.generation:
                return
            prior = self.landmarks.records()
            used = set()
            observations = []
            for observation, point in detections:
                key = self.landmarks.observe(observation['class_name'], stamp_ns, point,
                                             tuple(to_map[:2, 3]), used)
                self.mark_age(msg, observation)
                if key is not None and not observation['stale']:
                    observation['landmark_id'] = key
                    observations.append(observation)
            if self.depth_tracks is not None:
                if bin_view and bin_view.get('source') != 'depth_track':
                    x, y, _ = bin_view['target_xyz_base']
                    if (0 < x <= .55 and abs(y) <= .05 and bin_view.get('target_xyz_camera')
                            and bin_view.get('depth_stamp_ns') and not bin_view['stale']):
                        self.depth_tracks[self.trashbox_class] = generation, stamp_ns, bin_view
                    else:
                        self.depth_tracks.pop(self.trashbox_class, None)
                for v in visible:
                    if v['depth_valid'] and not v['stale'] and v['target_xyz_camera'][2] <= .46:
                        self.depth_tracks[v['class_name']] = generation, stamp_ns, v
                    else:
                        self.depth_tracks.pop(v['class_name'], None)
            records = self.landmarks.records()
            bin_record = next((record for record in records if record['label'] == self.trashbox_class), None)
            if records != prior:
                self.publish_landmark_markers(stamp, records)
                if bin_record and bin_record not in prior:
                    self.publish_trashbox_map(stamp, bin_record['position'])
            self.mark_age(msg, frame)
            self.collection_pub.publish(String(data=json.dumps(dict(frame=self.p['map_frame'],
                stamp=frame['stamp'], stale=frame['stale'], depth_tracks=tracked,
                landmarks=records, observations=observations, visible=visible, bin_view=bin_view,
                bin_reason=bin_reason, bin_map_reason='mapped' if bin_record else (bin_map_reason or bin_reason)),
                allow_nan=False)))

    def publish_landmark_markers(self, stamp, records):
        clear = Marker()
        clear.header.frame_id = self.p['map_frame']
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        markers = [] if records else [clear]
        for record in records:
            marker = Marker()
            marker.header = clear.header
            marker.ns, marker.id = 'collection', record['id']
            marker.action, marker.type = Marker.ADD, Marker.TEXT_VIEW_FACING
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = record['position']
            marker.pose.position.z += .15
            marker.pose.orientation.w = 1.
            marker.scale.z = .15
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (.25, .9, .65, 1.)
            marker.text = record['label']
            markers.append(marker)
            if record['label'] == self.trashbox_class:
                dot = Marker()
                dot.header = clear.header
                dot.ns, dot.id = 'trashbox_center', record['id']
                dot.action, dot.type = Marker.ADD, Marker.SPHERE
                dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = record['position']
                dot.pose.orientation.w = 1.
                dot.scale.x = dot.scale.y = dot.scale.z = .06
                dot.color.r, dot.color.g, dot.color.b, dot.color.a = (.25, .9, .65, 1.)
                markers.append(dot)
        self.landmark_markers.publish(MarkerArray(markers=markers))

    def localize_trashbox(self, generation, rgb, shape, box):
        stamp = rgb.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if stamp_ns <= 0:
            return  # TF interprets zero as latest, not the image capture time.
        status = {}
        self.localize(rgb, shape, box, status, landmark=True)
        point = status.get('target_xyz_map')
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp_seconds(rgb)
        if point is None or not -self.p['sync_slop_sec'] <= age <= self.p['max_observation_age_sec']:
            return
        with self.lock:
            if generation != self.generation:
                return
            position = self.trashbox_tracker.observe(stamp_ns, tuple(map(float, point)))
            if position is not None:
                first = not self.trashbox_confirmed
                self.publish_trashbox_map(stamp, position)
                if first:
                    x, y, z = position
                    self.get_logger().info(f'{self.trashbox_class} saved in {self.p["map_frame"]}: '
                                           f'({x:.2f}, {y:.2f}, {z:.2f}) m')

    def publish_trashbox_map(self, stamp, position):
        poses = PoseArray()
        poses.header.frame_id = self.p['map_frame']
        poses.header.stamp = stamp
        marker = Marker()
        marker.header = poses.header
        marker.ns = 'trashbox'
        marker.id = 0
        marker.action = Marker.ADD if position is not None else Marker.DELETE
        if position is not None:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = position
            pose.orientation.w = 1.0
            poses.poses = [pose]
            marker.type = Marker.TEXT_VIEW_FACING
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
            marker.pose.position.z += 0.15
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.18
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (0.20, 0.85, 1.0, 1.0)
            marker.text = self.trashbox_class
        self.trashbox_map_pub.publish(poses)
        self.trashbox_marker_pub.publish(marker)
        was_confirmed = self.trashbox_confirmed
        self.trashbox_confirmed = position is not None
        filename = self.p['trashbox_map_path']
        if filename and (was_confirmed or self.trashbox_confirmed):
            path = Path(filename).expanduser()
            temporary = path.with_suffix('.tmp')
            try:
                temporary.write_text(json.dumps({
                    'class_name': self.trashbox_class, 'frame_id': poses.header.frame_id,
                    'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec}, 'position_xyz_m': position,
                }, allow_nan=False) + '\n', encoding='utf-8')
                temporary.replace(path)
            except OSError as exc:
                self.get_logger().warning(f'Could not save trashbox map position: {exc}')

    def select_depth_frame(self, depths, rgb_stamp, status):
        by_delta = sorted(depths, key=lambda msg: abs(stamp_seconds(msg) - rgb_stamp))
        nearest_empty = None
        empty_count = 0
        for msg in by_delta:
            delta = abs(stamp_seconds(msg) - rgb_stamp)
            if delta > self.p['sync_slop_sec'] + 1e-6:
                break
            image = np.asarray(self.bridge.imgmsg_to_cv2(msg, 'passthrough'))
            if msg.encoding == '16UC1':
                usable = image.any()
            elif msg.encoding == '32FC1':
                usable = (np.isfinite(image) & (image > 0)).any()
            else:
                raise ValueError(f'Unsupported depth encoding: {msg.encoding}')
            if usable:
                status['empty_depth_candidates'] = empty_count
                return msg, image, delta
            empty_count += 1
            if nearest_empty is None:
                nearest_empty = (msg, image, delta)
        if nearest_empty is None:
            raise ValueError('No depth image within timestamp tolerance')
        # Pass the nearest empty frame to the sampler for its failure report and dump.
        status.update(empty_depth_candidates=empty_count, depth_frame_empty=True)
        return nearest_empty

    def sample_frame(self, rgb, depth_msg, depth_image, infos, shape, box, status, *, landmark=False):
        ci, di = infos['color'], infos['depth']
        if (ci.height, ci.width) != shape or (di.height, di.width) != (depth_msg.height, depth_msg.width):
            raise ValueError('CameraInfo dimensions do not match images')
        if ci.header.frame_id != rgb.header.frame_id or di.header.frame_id != depth_msg.header.frame_id:
            raise ValueError('CameraInfo/image frame_id mismatch')
        depth = np.asarray(depth_image, dtype=float)
        if depth_msg.encoding == '16UC1':
            depth *= 0.001
        elif depth_msg.encoding != '32FC1':
            raise ValueError(f'Unsupported depth encoding: {depth_msg.encoding}')
        limits = self.p['min_depth_m'], self.p['max_depth_m']
        distorted = any(not np.isfinite(x) or abs(x) > 1e-8 for info in (ci, di) for x in info.d)
        roi_half = self.p['depth_roi_half_size']
        use_box = self.p['depth_use_detection_box']
        use_grasp_roi = self.p['depth_use_grasp_roi']
        if landmark:
            x1, y1, x2, y2 = box
            height = y2 - y1
            box = (x1, y1 + .40 * height, x2, y1 + .90 * height)
            roi_half, use_box, use_grasp_roi = 0, False, False  # Sample the body below the opening.
        direct_sampling = use_box or use_grasp_roi or roi_half > 0
        if (landmark or distorted or direct_sampling) and depth_msg.header.frame_id == rgb.header.frame_id and depth.shape == shape:
            status['depth_alignment'] = 'aligned_same_pixels' if direct_sampling else 'calibrated_projection'
            try:
                point, count = sample_aligned_depth(
                    depth, box, ci.k, ci.d, ci.distortion_model, di.k, di.d, di.distortion_model,
                    *limits, self.p['min_depth_pixels'], roi_half=roi_half, use_box=use_box,
                    use_grasp_roi=use_grasp_roi)
            except InsufficientDepth as exc:
                self.save_depth_failure(rgb, depth, box, status, exc)
                raise
        else:
            if distorted or direct_sampling:
                raise ValueError('Depth is not aligned to the RGB optical frame')
            transform = self.matrix(rgb.header.frame_id,
                                    depth_msg.header.frame_id, rgb.header.stamp)
            registered = register_depth(depth, di.k, ci.k, transform, shape, *limits)
            point, count = sample_target(registered, box, ci.k, self.p['min_depth_pixels'])
        return point, count

    def save_depth_failure(self, rgb, depth, box, status, failure):
        now = time.monotonic()
        filename = self.p['depth_failure_path']
        if not filename or now - self.last_depth_dump < 1.:
            return
        self.last_depth_dump = now
        path = Path(filename)
        try:
            image = self.bridge.imgmsg_to_cv2(rgb, 'bgr8')
            tmp = path.with_suffix('.tmp.npz')
            np.savez(tmp, rgb_bgr=image, depth_m=depth, box=box, sample_region=failure.region,
                     status=json.dumps(dict(status, reason=str(failure))))
            tmp.replace(path)
        except (OSError, ValueError, RuntimeError) as exc:
            self.get_logger().warning(f'Could not save Depth failure: {exc}')

    @staticmethod
    def publish_point(publisher, header, xyz, frame=None):
        msg = PointStamped()
        msg.header.stamp = header.stamp
        msg.header.frame_id = frame or header.frame_id
        msg.point.x, msg.point.y, msg.point.z = map(float, xyz)
        publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Detector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop.set()
            node.worker.join()
            node.depth_worker.join()
            node.preview_worker.join()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
