import tempfile
import unittest
from pathlib import Path

import numpy as np

from aubo_thesis_experiments.detection_experiment import save_capture, summarize


class DetectionExperimentTest(unittest.TestCase):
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
