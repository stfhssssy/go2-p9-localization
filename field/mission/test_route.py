import math
import tempfile
import unittest
from pathlib import Path
from route import MARKER_START, map_point, read_points


class RouteTest(unittest.TestCase):
    def parse(self, data):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'input.csv'
            path.write_bytes(data)
            return read_points(path)

    def test_order_duplicates_and_bom(self):
        self.assertEqual(self.parse(b'\xef\xbb\xbf1,-2\r\n3,4\r\n1,-2\r\n'), [(1,-2),(3,4),(1,-2)])

    def test_empty(self):
        self.assertEqual(self.parse(b'\n'), [])

    def test_bad_row_rejects_entire_route(self):
        for line in (b'x,y', b'NaN,4', b'1,inf', b'3,', b'2,3,4', b'3'):
            with self.subTest(line=line), self.assertRaisesRegex(ValueError, 'line 2'):
                self.parse(b'1,3\n' + line)

    def test_marker_with_p9_body_yaw(self):
        x,y = map_point((1.25,.375), MARKER_START, (6,-2,math.pi/2))
        self.assertAlmostEqual(x, 6)
        self.assertAlmostEqual(y,-1)

    def test_restart_from_another_pose(self):
        x,y = map_point((4,6), (4,5,90), (-2,1,0))
        self.assertAlmostEqual(x,-1)
        self.assertAlmostEqual(y,1)
