from pathlib import Path
from types import SimpleNamespace as NS
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from check_can_position import PositionCheck


class CanCheckTest(unittest.TestCase):
    def setUp(self):
        self.check = PositionCheck('can', .00285)
        self.t = 1.
        self.obj = NS(class_name='can', confidence=.9, depth_valid=True, object_height=.060,
                      pose=NS(position=NS(x=-.1, y=-.65, z=.03285)))
        self.msg = NS(objects=[self.obj], observation_valid=True, sensor_frame='camera_color_optical_frame',
                      header=NS(frame_id='base_link', stamp=NS(to_sec=lambda: self.t)))

    def frames(self, count):
        for _ in range(count):
            self.t += .1
            result = self.check.observe(self.msg, self.t)
        return result

    def test_relative_and_surface(self):
        self.assertIsNone(self.frames(29))
        self.assertIsNone(self.check.observe(self.msg,self.t))
        self.assertAlmostEqual(self.frames(1)[2],60)
        self.obj.pose.position.x += .1
        self.assertAlmostEqual(self.frames(30)[3],100)
        self.obj.pose.position.y -= .1
        self.assertAlmostEqual(self.frames(30)[4],-100)

    def test_ambiguous_and_moving_target(self):
        self.frames(29)
        self.msg.objects.append(self.obj)
        self.assertIsNone(self.frames(1))
        self.msg.objects.pop()
        self.assertIsNone(self.frames(29))
        self.obj.pose.position.x += .1
        self.assertIsNone(self.frames(1))
        self.assertIsNone(self.check.origin)
        self.assertIsNotNone(self.frames(29))
