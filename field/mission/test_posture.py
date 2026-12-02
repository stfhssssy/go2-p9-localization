import unittest

from posture import HOLD_SECONDS, SIT, RISE_SIT, Posture, SportSample


class ReportTest(unittest.TestCase):
    def setUp(self):
        self.p = Posture()
        self.sample(0., mode=1, height=.32, pitch=0.)
        self.p.begin(SIT, 0.)

    def sample(self, t, mode=10, height=.23, pitch=.30, gyro=0., stamp=None):
        ns = round((10+(t if stamp is None else stamp))*1e9)
        self.p.observe(SportSample(ns, t, mode, height, pitch, 0., gyro))

    def test_stops_counting_when_robot_rocks(self):
        for i in range(20):
            self.sample(.1*(i+1))
        self.sample(2.1, gyro=.35)
        self.assertEqual(self.p.stable_seconds(), 0.)
        for i in range(22, 44):
            self.sample(i*.1)
        self.assertGreaterEqual(self.p.stable_seconds(), HOLD_SECONDS)

    def test_duplicate_or_gapped_samples_do_not_count_as_a_hold(self):
        self.sample(.1)
        self.sample(3.1, stamp=.1)
        self.assertFalse(self.p.fresh(3.1))
        self.sample(3.2)
        self.assertEqual(self.p.stable_seconds(), 0.)
        self.sample(3.3, stamp=3.0)
        self.assertTrue(self.p.fault)

    def test_mode_only_and_slowly_changing_height(self):
        for i in range(1, 25):
            self.sample(i*.1, height=.32, pitch=0.)
        self.assertEqual(self.p.stable_seconds(), 0.)
        for i in range(25, 55):
            self.sample(i*.1, height=.27-.0016*(i-25))
        self.assertLess(self.p.stable_seconds(), HOLD_SECONDS)

    def test_rise_requires_sustained_standing_near_baseline(self):
        self.sample(.1)
        self.p.begin(RISE_SIT, .1)
        for i in range(2, 10):
            self.sample(i*.1, mode=1)
        self.assertEqual(self.p.stable_seconds(), 0.)
        for i in range(10, 16):
            self.sample(i*.1, mode=1, height=.32, pitch=0.)
        self.assertGreater(self.p.stable_seconds(), .35)
