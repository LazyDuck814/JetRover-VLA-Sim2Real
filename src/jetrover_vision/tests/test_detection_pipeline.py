import ast
from collections import deque
import json
from pathlib import Path
import queue
import sys
from tempfile import TemporaryDirectory
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, Mock
import numpy as np

SOURCE = Path(__file__).resolve().parents[1] / 'scripts/detector.py'
sys.path.insert(0, str(SOURCE.parent))
from geometry import offset_surface_xy
from landmark_map import LandmarkMap, TrashboxTracker


class PipelineTests(unittest.TestCase):
    def setUp(self):
        tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Detector')
        names = ('process', 'localize', 'select_depth_frame', 'mission_callback', 'rgb_callback',
                 'best_detection', 'localize_trashbox', 'publish_trashbox_map', 'publish_preview',
                 'localize_collection', 'matrix')
        methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
        methods += [n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name in ('detection_status', 'offer_latest')]
        ns = dict(np=np, time=time, queue=queue, json=json, stamp_seconds=lambda m: m.stamp,
                  TransformException=LookupError, Time=NS(from_msg=lambda stamp: stamp),
                  rigid_transform=lambda *args: np.eye(4),
                  offset_surface_xy=offset_surface_xy, String=lambda **fields: NS(**fields),
                  cv2=NS(rectangle=Mock(), putText=Mock(), FONT_HERSHEY_SIMPLEX=0, LINE_AA=16,
                         getTextSize=lambda *args: ((45, 17), 6)))
        exec(compile(ast.Module(body=methods, type_ignores=[]), str(SOURCE), 'exec'), ns)
        self.methods = ns

    def test_buffered_older_depth_within_tolerance_does_not_wait(self):
        node = Mock()
        node.lock = threading.Lock()
        node.p = dict(depth_wait_wall_sec=.75, sync_slop_sec=.05,
                      base_frame='base', max_observation_age_sec=.5)
        depth = NS(stamp=.99, header=NS(stamp=NS(sec=0, nanosec=990000000)))
        node.select_depth_frame.return_value = (depth, np.ones((4, 4)), .01)
        node.depths = deque([depth])
        node.infos = {'color': 1, 'depth': 2}
        node.sample_frame.return_value = (np.array([0., 0., .4]), 20)
        node.matrix.return_value = np.eye(4)
        node.get_clock.return_value.now.return_value.nanoseconds = 1010000000
        status = {}
        rgb = NS(stamp=1., header=NS(frame_id='rgb', stamp=NS()))
        self.methods['localize'](node, rgb, (360, 640), [1, 1, 10, 10], status)
        node.stop.wait.assert_not_called()
        self.assertTrue(status['depth_valid'])

    def test_empty_nearest_depth_uses_fresh_neighbor_only(self):
        node = Mock()
        node.p = {'sync_slop_sec': .05}
        node.bridge.imgmsg_to_cv2.side_effect = lambda msg, _: msg.image
        empty = NS(stamp=1.01, encoding='16UC1', image=np.zeros((4, 4), dtype=np.uint16))
        fresh = NS(stamp=.97, encoding='16UC1', image=np.full((4, 4), 350, dtype=np.uint16))
        old = NS(stamp=.90, encoding='16UC1', image=fresh.image)
        select = self.methods['select_depth_frame']
        status = {}
        self.assertIs(select(node, [old, fresh, empty], 1., status)[0], fresh)
        self.assertEqual(status['empty_depth_candidates'], 1)
        status = {}
        self.assertIs(select(node, [old, empty], 1., status)[0], empty)
        self.assertTrue(status['depth_frame_empty'])

    def test_collection_tf_retries_only_until_shared_deadline(self):
        node = Mock()
        node.stop.wait.return_value = False
        node.tf.lookup_transform.side_effect = [LookupError(), Mock(), LookupError()]
        matrix = self.methods['matrix']
        matrix(node, 'map', 'base', 1, time.monotonic() + .05)
        node.stop.wait.assert_called_once()
        with self.assertRaises(LookupError):
            matrix(node, 'map', 'base', 1, time.monotonic() - .01)
        node.stop.wait.assert_called_once()

    def test_delayed_depth_shared_by_multiple_detections(self):
        node = Mock(lock=threading.Lock(), depths=deque(), infos={'color': 1, 'depth': 2})
        node.p = dict(sync_slop_sec=.05, base_frame='base', max_observation_age_sec=.3)
        depth = NS(stamp=1., header=NS(stamp=NS(sec=1, nanosec=0)))
        node.stop.wait.side_effect = lambda _: node.depths.append(depth)
        node.select_depth_frame.return_value = (depth, np.ones((4, 4)), 0.)
        node.sample_frame.return_value = (np.array([0., 0., .4]), 20)
        node.matrix.return_value = np.eye(4)
        node.get_clock.return_value.now.return_value.nanoseconds = 1010000000
        rgb = NS(stamp=1., header=NS(frame_id='rgb', stamp=NS()))
        context = {'deadline': time.monotonic() + .05}
        node.depth_tracks = None
        for landmark in (False, True):
            status = {}
            self.methods['localize'](node, rgb, (4, 4), [1, 1, 3, 3], status,
                                     landmark=landmark, collection=True, context=context)
            self.assertTrue(status['base_valid'])
        node.stop.wait.assert_called_once()
        node.matrix.assert_called_once()
        node.select_depth_frame.assert_called_once()

    def test_isaac_bin_rejects_point_above_rim_at_same_forward_distance(self):
        node = Mock(depth_tracks={})
        node.p = dict(sync_slop_sec=.1, max_observation_age_sec=.5, base_frame='base')
        node.get_clock.return_value.now.return_value.nanoseconds = 1010000000
        rgb = NS(stamp=1., header=NS(frame_id='rgb', stamp=NS()))
        depth = NS(header=NS(stamp=NS(sec=1, nanosec=0)))
        context = dict(deadline=time.monotonic(), frame=(depth, np.ones((4, 4)), 0., {}),
                       to_base=np.eye(4))
        for z, valid in ((.10, False), (.01, True)):
            node.sample_frame.return_value = (np.array([.214, 0., z]), 20)
            status = {}
            self.methods['localize'](node, rgb, (4, 4), [1, 1, 3, 3], status,
                                     landmark=True, collection=True, context=context)
            self.assertEqual(status['base_valid'], valid)
            self.assertEqual(status['depth_valid'], valid)

    def test_preview_keeps_only_latest_frame_without_blocking_inference(self):
        node = Mock()
        node.lock = threading.Lock()
        node.generation = 0
        node.inference_paused = False
        node.p = dict(confidence=.3, imgsz=640, device='cpu', sync_slop_sec=.05,
                      max_observation_age_sec=.5, base_frame='base', target_class='redblock', use_depth=True)
        node.pending = queue.Queue(1)
        node.localization_pending = queue.Queue(1)
        node.preview_pending = queue.Queue(1)
        node.class_ids = [0]
        node.trashbox_ids = []
        node.predict_class_ids = [0]
        node.model.predict.return_value = [NS(boxes=None)]
        node.bridge.imgmsg_to_cv2.return_value = np.zeros((4, 4, 3))
        node.get_clock.return_value.now.return_value.nanoseconds = 1010000000
        node.image_pub.get_subscription_count.return_value = 1
        node.jpeg_pub.get_subscription_count.return_value = 0
        node.bridge.cv2_to_imgmsg.side_effect = lambda *a, **k: NS()
        for i in range(3):
            msg = NS(stamp=1., width=4, height=4, header=NS(
                frame_id='rgb', stamp=NS(sec=1, nanosec=i)))
            self.methods['process'](node, 0, msg)
        node.image_pub.publish.assert_not_called()
        node.localize.assert_not_called()
        self.assertEqual(node.preview_pending.get()[1].stamp.nanosec, 2)
        self.assertEqual(node.localization_pending.qsize(), 1)
        self.assertEqual(node.localization_pending.get()[1].header.stamp.nanosec, 2)

    def test_collection_preview_draws_other_target_and_bin_when_first_target_is_absent(self):
        node = Mock(lock=threading.Lock(), generation=0, inference_paused=False)
        node.p = dict(confidence=.3, imgsz=640, device='cpu', sync_slop_sec=.05,
                      max_observation_age_sec=.5, base_frame='base', target_class='blacklego',
                      use_depth=True, map_collectibles=True)
        node.class_names = {0: 'blacklego', 1: 'greenblock', 2: 'trashbox'}
        node.preview_pending = queue.Queue(1)
        node.localization_pending = queue.Queue(1)
        node.best_detection.side_effect = [None, ([40, 15, 60, 35], .9, 2)]
        boxes = MagicMock()
        boxes.__len__.return_value = 2
        boxes.cls.cpu.return_value.numpy.return_value = np.array([1, 2])
        boxes.conf.cpu.return_value.numpy.return_value = np.array([.8, .9])
        boxes.xyxy.cpu.return_value.tolist.return_value = [[5, 10, 20, 30], [40, 15, 60, 35]]
        node.model.predict.return_value = [NS(boxes=boxes)]
        node.bridge.imgmsg_to_cv2.return_value = np.zeros((48, 64, 3), dtype=np.uint8)
        node.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000
        node.image_pub.get_subscription_count.return_value = 1
        node.jpeg_pub.get_subscription_count.return_value = 0
        msg = NS(stamp=1., width=64, height=48,
                 header=NS(frame_id='rgb', stamp=NS(sec=1, nanosec=0)))

        self.methods['process'](node, 0, msg)
        _, header, image, detections = node.preview_pending.get_nowait()
        self.methods['publish_preview'](node, header, image, detections)

        labels = [call.args[1] for call in self.methods['cv2'].putText.call_args_list]
        self.assertEqual(labels, ['greenblock 0.80', 'trashbox 0.90'])
        self.assertEqual([call.args[-1] for call in self.methods['cv2'].rectangle.call_args_list], [3, -1, 3, -1])
        self.assertTrue(all(call.args[-2] == 2 for call in self.methods['cv2'].putText.call_args_list))
        status = node.localization_pending.get_nowait()[3]
        self.assertFalse(status['found'])
        self.assertTrue(status['trashbox_visible'])
        self.assertFalse(status['depth_valid'])

    def test_map_uses_one_pixel_for_bins_and_objects(self):
        node = Mock(lock=threading.Lock(), generation=0, depth_tracks=None)
        node.p = dict(use_depth=True, map_frame='map', base_frame='base', collection_classes=['blacklego'],
                      map_require_full_box=True, trashbox_center_offset_m=0.)
        node.trashbox_class = 'trashbox'
        node.landmarks = LandmarkMap('trashbox', 0., .75, .15, ('blacklego', 'trashbox'), 0.)
        node.matrix.return_value = np.eye(4)
        stamp = dict(sec=1, nanosec=0)
        msg = NS(header=NS(stamp=NS(**stamp)))
        boxes = [([1, 1, 18, 20], True), ([610, 1, 639, 359], True),
                 ([0, 1, 18, 30], False), ([1, 0, 18, 30], False),
                 ([602, 11, 640, 90], False), ([20, 11, 80, 360], False)]
        for label in ('blacklego', 'trashbox'):
            node.class_names = {0: label}
            for box, mapped in boxes:
                node.landmarks.reset()
                selected = dict(stamp=stamp, frame_id='rgb', base_frame='base', width=640, height=360,
                                stale=False, age_sec=.05, class_id=0, class_name=label, box=box,
                                base_valid=True, depth_valid=True, target_xyz_base=[.5, .1, 0.])
                self.methods['localize_collection'](node, 0, msg, (360, 640), selected,
                                                    [(box, .9, 0)], {'deadline': 0.})
                packet = json.loads(node.collection_pub.publish.call_args.args[0].data)
                self.assertEqual(len(packet['observations']), int(mapped), box)
                self.assertEqual([row['label'] for row in packet['landmarks']], [label] if mapped else [])
                if label == 'trashbox':
                    self.assertEqual(packet['bin_view']['box'], box)
                    self.assertEqual(packet['bin_map_reason'], 'mapped' if mapped else 'outside_bin_map_window')

    def test_collection_keeps_the_visible_cube_when_map_tf_is_missing(self):
        node = Mock(lock=threading.Lock(), generation=0, depth_tracks={})
        node.p = dict(use_depth=True, map_frame='map', base_frame='base', collection_classes=['redblock'])
        node.class_names = {0: 'redblock'}
        node.trashbox_class = 'trashbox'
        node.matrix.side_effect = LookupError('Map TF unavailable')
        node.landmarks.unique_labels = {'redblock'}
        node.landmarks.records.return_value = []
        stamp = dict(sec=1, nanosec=0)
        box = [90, 180, 110, 205]
        frame = dict(stamp=stamp, frame_id='rgb', base_frame='base', width=640, height=360,
                     stale=False, age_sec=.05)
        status = self.methods['detection_status'](frame, 'redblock', None, True)
        msg = NS(header=NS(stamp=NS(**stamp)))

        boxes = [(box, .9, 0), ([91, 180, 111, 205], .8, 0)]
        self.methods['localize_collection'](node, 0, msg, (360, 640), status, boxes, {'deadline': 0.})

        data = json.loads(node.collection_pub.publish.call_args.args[0].data)
        self.assertEqual(data['observations'], [])
        self.assertEqual(data['visible'][0]['class_name'], 'redblock')
        self.assertEqual(data['visible'][0]['box'], box)
        self.assertFalse(data['visible'][0]['depth_valid'])
        self.assertEqual(len(data['visible']), 1)
        node.localize.assert_called_once()

        node.class_names = {0: 'trashbox'}
        def localize(rgb, shape, box, observation, **kwargs):
            observation.update(base_valid=True, depth_valid=True, target_xyz_base=[.32, .001, 0.])
        node.localize.side_effect = localize
        self.methods['localize_collection'](node, 0, msg, (360, 640), status, boxes, {'deadline': 0.})
        data = json.loads(node.collection_pub.publish.call_args.args[0].data)
        self.assertEqual(data['observations'], [])
        self.assertEqual(data['visible'], [])
        self.assertEqual(data['bin_view']['target_xyz_base'], [.32, .001, 0.])
        self.assertEqual(data['bin_map_reason'], 'missing_map_tf')

        def track(rgb, shape, roi, observation, **kwargs):
            self.assertTrue(kwargs['landmark'])
            observation.update(found=True, base_valid=True, depth_valid=True,
                               target_xyz_camera=[0., 0., .27], depth_stamp_ns=1_100_000_000,
                               target_xyz_base=[.30, .001, 0.])
        node.localize.side_effect = track
        node.depth_tracks['trashbox'] = (0, 900_000_000, dict(
            box=box, target_xyz_base=[.32, .001, 0.], target_xyz_camera=[0., 0., .29],
            depth_stamp_ns=900_000_000, landmark_id=2))
        for expected in (True, False):
            self.methods['localize_collection'](node, 0, msg, (360, 640), status, [], None)
            data = json.loads(node.collection_pub.publish.call_args.args[0].data)
            self.assertEqual(bool(data['bin_view']), expected)
            if expected:
                self.assertEqual(data['bin_view']['landmark_id'], 2)
                self.assertEqual(data['bin_view']['source'], 'depth_track')
            self.assertEqual(data['observations'], [])


    def test_pause_after_approach_discards_work_and_can_resume(self):
        node = Mock()
        node.lock = threading.Lock()
        node.generation = 0
        node.inference_paused = False
        node.depths = deque([object()])
        node.pending = queue.Queue(1)
        node.localization_pending = queue.Queue(1)
        node.preview_pending = queue.Queue(1)
        queues = (node.pending, node.localization_pending, node.preview_pending)
        for pending in queues:
            pending.put(object())
        callback = self.methods['mission_callback']
        callback(node, NS(data=json.dumps({'state': 'APPROACHING'})))
        self.assertFalse(node.inference_paused)
        callback(node, NS(data=json.dumps({'state': 'GRASPING'})))
        self.assertTrue(node.inference_paused)
        self.assertEqual(node.generation, 1)
        self.assertTrue(all(p.empty() for p in queues))
        self.methods['process'](node, 0, Mock())
        self.methods['rgb_callback'](node, NS(stamp=1.))
        node.model.predict.assert_not_called()
        self.assertTrue(node.pending.empty())
        for state in ('GRASPING', 'SETTING_CARRY_POSE', 'RETURNING_HOME', 'DONE'):
            callback(node, NS(data=json.dumps({'state': state})))
            self.assertTrue(node.inference_paused)
        callback(node, NS(data=json.dumps({'state': 'EXPLORING'})))
        self.assertFalse(node.inference_paused)
        self.assertEqual(node.generation, 2)

    def test_trashbox_is_selected_separately_from_pick_target(self):
        best = self.methods['best_detection']
        boxes = NS(xyxy=[NS(cpu=lambda: NS(numpy=lambda: np.array([1, 2, 3, 4]))),
                         NS(cpu=lambda: NS(numpy=lambda: np.array([5, 6, 7, 8])))])
        ids = np.array([5, 0])
        scores = np.array([.9, .6])
        self.assertEqual(best(boxes, ids, scores, [0]), ([5, 6, 7, 8], .6, 0))
        self.assertEqual(best(boxes, ids, scores, [5]), ([1, 2, 3, 4], .9, 5))
        self.assertIsNone(best(boxes, ids, scores, []))

    def test_trashbox_projects_with_capture_time_and_does_not_publish_pick_point(self):
        node = Mock()
        node.lock = threading.Lock()
        node.p = dict(sync_slop_sec=.05, map_frame='test_map', trashbox_center_offset_m=.05,
                      depth_wait_wall_sec=.05)
        stamp = NS(sec=1, nanosec=0)
        depth = NS(stamp=.99, header=NS(stamp=stamp))
        node.depths = deque([depth])
        node.infos = {'color': 1, 'depth': 2}
        node.select_depth_frame.return_value = (depth, np.ones((4, 4)), .01)
        node.sample_frame.return_value = (np.array([.3, .4, 1.]), 20)
        transform = np.eye(4)
        transform[:3, 3] = [2., 3., 4.]
        node.matrix.return_value = transform
        rgb = NS(stamp=1., header=NS(frame_id='rgb', stamp=stamp))
        status = {}
        self.methods['localize'](node, rgb, (4, 4), [0, 0, 4, 4], status, landmark=True)
        node.matrix.assert_called_once()
        self.assertEqual(node.matrix.call_args.args[:3], ('test_map', 'rgb', stamp))
        node.publish_point.assert_not_called()
        np.testing.assert_allclose(status['target_xyz_map'], [2.33, 3.44, 5.])

    def test_zero_confirmation_maps_first_valid_coordinate(self):
        landmarks = LandmarkMap('trashbox', 0., .75, .25, object_seconds=0.)
        for label in ('trashbox', 'greenblock'):
            self.assertIsNotNone(landmarks.observe(label, 1, (1., 2., .3), (0., 0.), set()))
        self.assertEqual(len(landmarks.records()), 2)

    def test_trashbox_confirmation_requires_consistent_fresh_samples(self):
        tracker = TrashboxTracker(3., .75, .25)
        for i in range(6):
            self.assertIsNone(tracker.observe(i * 500_000_000, (1., 2., .3)))
        self.assertIsNone(tracker.observe(2_500_000_000, (1., 2., .3)))
        self.assertEqual(tracker.observe(3_000_000_000, (1.1, 2., .3)), (1., 2., .3))
        self.assertIsNone(tracker.observe(4_000_000_000, (1., 2., .3)))
        self.assertIsNone(tracker.observe(5_000_000_000, (1., 2., .3)))
        self.assertIsNone(tracker.observe(5_500_000_000, (2., 2., .3)))
        self.assertEqual(tracker.samples, [(5_500_000_000, (2., 2., .3))])

    def test_map_confirms_separate_objects_and_requires_bin_evidence(self):
        landmarks = LandmarkMap('trashbox', .30, .75, .25)
        for i in range(5):
            used = set()
            stamp = (i + 1) * 100_000_000
            for x in (1., 2.):
                landmarks.observe('redblock', stamp, (x, 1., .03), (0., 0.), used)
            landmarks.observe('trashbox', stamp, (3., 1., .2), (0., 0.), used)
            if i < 3:
                self.assertNotIn('trashbox', [row['label'] for row in landmarks.records()])
        records = landmarks.records()
        self.assertEqual([r['label'] for r in records], ['redblock', 'redblock', 'trashbox'])
        self.assertEqual(len({r['id'] for r in records}), 3)
        landmarks.reset()
        self.assertEqual(landmarks.records(), [])

    def test_isaac_map_keeps_one_id_when_the_same_label_is_seen_from_another_pose(self):
        landmarks = LandmarkMap('trashbox', .30, .75, .25, unique_labels=('redblock', 'trashbox'))
        for stamp in (1_000_000_000, 1_100_000_000, 1_200_000_000):
            landmarks.observe('redblock', stamp, (1., 1., .03), (0., 0.), set())
        first, = landmarks.records()
        used = set()
        self.assertEqual(landmarks.observe('redblock', 1_300_000_000, (1.4, 1., .03), (0., 0.), used),
                         first['id'])
        self.assertIsNone(landmarks.observe('redblock', 1_300_000_000, (2., 1., .03), (0., 0.), used))
        self.assertEqual(landmarks.records(), [first])
        for stamp in (1_400_000_000, 1_500_000_000):
            landmarks.observe('redblock', stamp, (1.4, 1., .03), (0., 0.), set())
        updated, = landmarks.records()
        self.assertEqual(updated['id'], first['id'])
        self.assertEqual(updated['position'], (1.4, 1., .03))

    def test_trashbox_pose_is_saved_and_reset_without_shifting_its_height(self):
        def pose():
            return NS(position=NS(), orientation=NS())

        class Marker:
            ADD, DELETE, TEXT_VIEW_FACING = range(3)

            def __init__(self):
                self.pose = pose()
                self.scale, self.color = NS(), NS()

        self.methods.update(Pose=pose, PoseArray=lambda: NS(header=NS(), poses=[]),
                            Marker=Marker, Path=Path)
        publish = self.methods['publish_trashbox_map']
        node = Mock(trashbox_class='trashbox', trashbox_confirmed=False)
        stamp = NS(sec=3, nanosec=0)
        with TemporaryDirectory(dir=SOURCE.parents[1]) as directory:
            path = Path(directory) / 'trashbox_map.json'
            node.p = dict(map_frame='map', trashbox_map_path=str(path))
            publish(node, stamp, None)
            self.assertFalse(path.exists())
            publish(node, stamp, (1., 2., .3))
            self.assertEqual(json.loads(path.read_text())['position_xyz_m'], [1., 2., .3])
            self.assertEqual(node.trashbox_map_pub.publish.call_args.args[0].poses[0].position.z, .3)
            self.assertAlmostEqual(node.trashbox_marker_pub.publish.call_args.args[0].pose.position.z, .45)
            publish(node, stamp, None)
            self.assertIsNone(json.loads(path.read_text())['position_xyz_m'])
            self.assertEqual(node.trashbox_map_pub.publish.call_args.args[0].poses, [])
            self.assertEqual(node.trashbox_marker_pub.publish.call_args.args[0].action, Marker.DELETE)


if __name__ == '__main__':
    unittest.main()
