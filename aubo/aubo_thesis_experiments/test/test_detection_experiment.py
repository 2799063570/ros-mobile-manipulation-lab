import csv
from datetime import datetime
from unittest.mock import patch
import json
import tempfile
import unittest
from pathlib import Path
from threading import Event
from types import SimpleNamespace

import cv2
import numpy as np

from aubo_thesis_experiments import vision_plots
from aubo_thesis_experiments.paired_joints import pair_folders
from aubo_thesis_experiments.run_directory import export_run
from aubo_thesis_experiments.detection_experiment import save_capture, summarize
from aubo_thesis_experiments.video_experiment import compare_video, fixed_statistics, video_writer


class DetectionExperimentTest(unittest.TestCase):
    def test_model_colors_follow_labels_even_when_order_changes(self):
        from matplotlib.colors import to_hex
        from matplotlib.figure import Figure
        data = dict(n=2, times=np.ones((2, 2)), counts=np.full((2, 2, 3), 4),
                    references=[{'id': 'test'}], hits=np.ones((2, 2, 1), dtype=int),
                    extra=np.zeros((2, 2), dtype=int), targets=[4, 4, 4])
        expected = {'GC-YOLO': '#c52f3e', 'YOLO11n-OBB': '#2166ac'}
        for models in (vision_plots.MODELS, dict(reversed(list(vision_plots.MODELS.items())))):
            with patch.object(vision_plots, 'MODELS', models):
                for kind in ('latency', 'series', 'confidence'):
                    fig = Figure()
                    vision_plots._curves(fig, dict(data, confidence=data['times']), kind)
                    for ax in fig.axes:
                        self.assertEqual([line.get_linestyle() for line in ax.lines],
                                         ['-', '-', '--'] if kind == 'series' else ['-', '-'])
                        for line in ax.lines[:2]:
                            self.assertEqual(to_hex(line.get_color()), expected[line.get_label().split()[0]])
                fig = Figure()
                vision_plots._errors(fig, data)
                for axis in fig.axes:
                    self.assertEqual(to_hex(axis.images[0].cmap(1.)), expected[axis.get_title().split()[0]])

    @patch('aubo_thesis_experiments.run_directory.datetime')
    def test_local_time_names_duplicate_saves_and_legacy_pairs(self, clock):
        clock.now.return_value = datetime(2026, 12, 14, 9, 5, 7)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for suffix in ('', '-02', '-03'):
                folder = save_capture(root, {'schema_version': 1}, {})
                self.assertEqual(folder.name, 'detection-20261214090507' + suffix)
                self.assertEqual(json.loads((folder/'capture.json').read_text())['capture_id'], folder.name)
            legacy = root / 'pair-legacy'
            legacy.mkdir()
            (legacy/'pair.json').write_text('{"pair_id":"legacy"}')
            first = export_run(legacy, root, 'planning')
            second = export_run(legacy, root, 'planning')
            self.assertEqual(first.name, 'planning-20261214090507')
            self.assertEqual(second.name, 'planning-20261214090507-02')
            self.assertCountEqual(pair_folders(root), [legacy, first, second])
            self.assertEqual((second/'pair.json').read_bytes(), (legacy/'pair.json').read_bytes())

    def test_manual_reference_counts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'frames.csv').write_text('model,frame,threshold,predict_ms,bottle,can,box\n'
                                             'yolo11n,0,0.25,2,3,4,0\ngc_yolo,0,0.25,3,3,3,0\n')
            self.assertNotIn('targets', vision_plots.read_batch(root)[.25])
            vision_plots.save_targets(root, [3, 3, 0])
            data = vision_plots.read_batch(root)[.25]
            self.assertEqual(data['targets'], [3, 3, 0])
            stats = vision_plots.accuracy(data)
            self.assertEqual(list(stats), ['数量相符'])
            self.assertEqual(stats['数量相符'][:, 0].tolist(), [[True, False, True], [True, True, True]])
            for invalid in ([3, 3], [3, -1, 0], [True, 3, 3]):
                with self.assertRaises(ValueError):
                    vision_plots.save_targets(root, invalid)
            self.assertEqual(vision_plots.read_batch(root)[.25]['targets'], [3, 3, 0])

    def test_fixed_no_render_finishes_capture_before_prediction(self):
        closed = Event()
        calls = []

        def source():
            try:
                for i in range(5):
                    stamp = SimpleNamespace(to_nsec=lambda i=i: i*33000000)
                    yield SimpleNamespace(header=SimpleNamespace(seq=i, stamp=stamp),
                                          width=10, height=10, encoding='rgb8', data=b'x'*300)
            finally:
                closed.set()

        def predict(msg):
            self.assertTrue(closed.is_set())
            calls.append(msg.header.seq)
            box = dict(class_id=1, class_name='can', confidence=.4, center_x=5, center_y=5,
                       width=3, height=4, angle=0, orientation_valid=True)
            meta = dict(render=False, settings=dict(confidence=.001), models={},
                        order=['gc_yolo', 'yolo11n'], inference_ms=dict(yolo11n=2, gc_yolo=3), pair_ms=5)
            return dict(metadata=meta, predictions=dict(yolo11n=[], gc_yolo=[box, dict(box, confidence=.7)]))

        with tempfile.TemporaryDirectory() as directory:
            out = Path(directory) / 'report'
            report = fixed_statistics(out, 'test', source(), 3, predict, Event(), lambda _: None)
            self.assertEqual(calls, [0, 0, 0, 0, 1, 2])
            self.assertEqual([m['detections'] for m in report['models']], [0, 6, 0, 3])
            self.assertEqual([m['multiple_same_class_frames'] for m in report['models']], [0, 3, 0, 0])
            self.assertEqual(report['frames'], 3)
            self.assertEqual({p.name for p in out.iterdir()},
                             {'models.csv', 'detections.csv', 'frames.csv', 'summary.json'})
            with (out / 'detections.csv').open() as f:
                self.assertEqual(len(list(csv.DictReader(f))), 6)
            records = vision_plots.read_batch(out)
            self.assertEqual(list(records), [.60, .25])
            self.assertEqual(records[.25]['counts'][1, :, 1].tolist(), [2, 2, 2])
            self.assertEqual(records[.60]['counts'][1, :, 1].tolist(), [1, 1, 1])
            self.assertNotIn('matched', records[.60]['charts'])
            self.assertIn('预测含通信', records[.60]['timing'])
            records[.25]['targets'] = [0, 2, 0]
            stats = vision_plots.accuracy(records[.25])
            self.assertEqual(list(stats), ['数量相符'])
            self.assertEqual(stats['数量相符'].all(axis=2).sum(axis=1).tolist(), [0, 3])
            self.assertTrue(np.isnan(records[.60]['confidence'][0]).all())
            saved = vision_plots.save_batch(out, Path(directory) / 'saved')
            self.assertRegex(saved.name, r'^detection-\d{14}$')
            self.assertEqual(vision_plots.batches(saved / 'models.csv'), [saved])
            for original in out.iterdir():
                self.assertEqual(original.read_bytes(), (saved / original.name).read_bytes())
            with self.assertRaises(ValueError):
                vision_plots.save_batch(out, out / 'nested')
            with self.assertRaisesRegex(ValueError, '未达到'):
                fixed_statistics(out, 'test', source(), 6, predict, Event(), lambda _: None)
            self.assertEqual(len(calls), 6)

    def test_static_scene_matching_and_incomplete_pairs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            folder = root / 'evaluation'
            folder.mkdir()
            (folder / 'reference.csv').write_text('id,class_name\nB1,bottle\nB2,bottle\nC1,can\n')
            header = 'model,frame,threshold,ms,bottle,can,box,B1,B2,C1,matched,extras\n'
            a = 'yolo11n,0,0.6,2,2,1,0,1,0,1,2,1\n'
            b = 'gc_yolo,0,0.6,3,2,1,0,1,1,1,3,0\n'
            path = folder / 'frames.csv'
            path.write_text(header + a + b, encoding='utf-8-sig')
            data = vision_plots.read_batch(folder)[.6]
            self.assertEqual(data['matched'][:, 0].tolist(), [[1, 1, 0], [2, 1, 0]])
            self.assertEqual(data['extra'][:, 0].tolist(), [1, 0])
            self.assertEqual(data['targets'], [2, 1, 0])
            stats = vision_plots.accuracy(data)
            self.assertTrue(stats['数量相符'].all())
            self.assertEqual(stats['该类全对'].all(axis=2).ravel().tolist(), [False, True])
            data['counts'][1, 0, 0] += 1
            stats = vision_plots.accuracy(data)
            self.assertTrue(stats['全部匹配'][1, 0, 0])
            self.assertFalse(stats['该类全对'][1, 0, 0])
            self.assertIn('errors', data['charts'])
            path.write_text(header + a)
            with self.assertRaisesRegex(ValueError, '记录不完整'):
                vision_plots.read_batch(folder)
            path.write_text(header + a + b)
            (root / 'frames.csv').write_text('model,frame,threshold,predict_ms,bottle,can,box\n'
                                             'yolo11n,0,0.6,2,2,1,0\ngc_yolo,0,0.6,3,2,1,0\n')
            self.assertEqual(vision_plots.batches(root), [root])
            self.assertIn('objects', vision_plots.read_batch(root)[.6]['charts'])
            path.write_text(header + a + b.replace('0.6', '0.25'))
            with self.assertRaisesRegex(ValueError, '阈值不一致'):
                vision_plots.read_batch(root)

    def test_paired_video_and_sparse_labels(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            path = root / 'source.avi'
            output = root / 'results'
            writer = video_writer(path, 2, 160, 120)
            for level in (0, 80, 160):
                writer.write(np.full((120, 160, 3), level, dtype=np.uint8))
            writer.release()
            calls = []

            def predict(image, index, seconds):
                calls.append((index, seconds))
                box = dict(class_id=0, class_name='can', confidence=.9 if index else .1,
                           center_x=80, center_y=60, width=80, height=60, angle=0, orientation_valid=True)
                meta = dict(models={'yolo11n': {'sha256': 'a'}, 'gc_yolo': {'sha256': 'b'}},
                            settings=dict(confidence=.001, parallel=True), display_confidence=.25,
                            inference_ms=dict(yolo11n=10, gc_yolo=14), pair_ms=16)
                record = dict(schema_version=1, width=160, height=120, metadata=meta,
                              predictions=dict(yolo11n=[box], gc_yolo=[]))
                return record, dict(yolo11n=image, gc_yolo=image)

            compare_video(path, output, predict, Event(), lambda *_: None)
            self.assertEqual(vision_plots.read_batch(output)[.25]['n'], 3)
            self.assertEqual(calls, [(0, 0.), (1, .5), (2, 1.)])
            report = json.loads((output / 'summary.json').read_text())
            self.assertEqual(report['weights']['gc_yolo']['sha256'], 'b')
            self.assertEqual(report['models'][0]['can'], 2)
            self.assertEqual(report['models'][1]['empty_frames'], 3)
            self.assertIsNone(report['models'][1]['mean_confidence'])
            self.assertEqual(report['pair_fps'], 62.5)
            with (output / 'frames.csv').open() as f:
                self.assertEqual(len(list(csv.DictReader(f))), 6)
            with (output / 'detections.csv').open() as f:
                self.assertEqual(len(list(csv.DictReader(f))), 3)
            video = cv2.VideoCapture(str(output / 'comparison.avi'))
            try:
                for _ in range(3):
                    self.assertEqual(video.read()[1].shape, (160, 320, 3))
                self.assertFalse(video.read()[0])
            finally:
                video.release()
            self.assertEqual(len(list((output / 'samples').glob('*.png'))), 2)
            (output / 'samples/frame_0000002.txt').write_text('0 .5 .5 .5 .5')
            rows = summarize(output / 'captures', output / 'samples', ['can'])['models']
            self.assertEqual((rows[0]['labeled_frames'], rows[0]['tp'], rows[1]['fn']), (1, 1, 1))

    def test_duplicate_detections_negative_frames_and_missing_labels(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            labels = root / 'labels'
            captures = root / 'captures'
            labels.mkdir()
            hit = dict(class_name='can', confidence=.9, center_x=50, center_y=50,
                       width=20, height=20, angle=0, orientation_valid=True)
            image = np.zeros((100, 100, 3), dtype=np.uint8)

            def capture(baseline, proposed):
                record = dict(schema_version=1, width=100, height=100,
                              metadata=dict(settings={'confidence': .001},
                                            inference_ms={'yolo11n': 10, 'gc_yolo': 20},
                                            models={'yolo11n': {'sha256': 'one'},
                                                    'gc_yolo': {'sha256': 'two'}}),
                              predictions={'yolo11n': baseline, 'gc_yolo': proposed})
                return save_capture(captures, record, {'original': image}).name

            positive = capture([hit, dict(hit, confidence=.6)], [hit])
            (labels / (positive + '.txt')).write_text('0 .4 .4 .6 .4 .6 .6 .4 .6\n')
            negative = capture([dict(hit, confidence=.95)], [])
            (labels / (negative + '.txt')).touch()
            missing = capture([], [hit])
            result = summarize(captures, labels, ['can'])
            first, second = result['models']
            self.assertEqual((first['tp'], first['fp'], first['fn']), (1, 2, 0))
            self.assertAlmostEqual(first['map50'], .5)
            self.assertEqual(second['map50_95'], 1)
            self.assertEqual(second['labeled_frames'], 2)
            self.assertEqual(second['frames'], 3)
            self.assertEqual(result['missing_labels'], [missing])
            self.assertNotIn('precision', summarize(captures)['models'][0])


if __name__ == '__main__':
    unittest.main()
