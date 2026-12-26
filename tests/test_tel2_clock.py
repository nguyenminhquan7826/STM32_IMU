import binascii
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from audit_tel2_clock import audit, frames


def capture():
    for i in range(320):
        ms = (0xfffff800 + i * 40) & 0xffffffff
        body = f'TEL,2,{i},{ms},0,{ms},0,0,0,75,0,0,{ms},0,0,0,0,30,3,0,0,0,0,{(ms-5)&0xffffffff},{ms},10,5,0'.encode()
        line = body + b',%04X\r\n' % binascii.crc_hqx(body, 65535)
        yield i * 0.040 * 0.981, line


class ClockTest(unittest.TestCase):
    def test_wrap(self):
        for slope in audit((h, next(frames([line]))) for h, line in capture()):
            self.assertAlmostEqual(slope, 0.981, places=8)

    def test_corruption_and_gap(self):
        rows = list(capture())
        self.assertFalse(list(frames([rows[10][1].replace(b'75', b'77')])))
        del rows[10]
        with self.assertRaises(ValueError):
            audit((h, next(frames([line]))) for h, line in rows)


if __name__ == '__main__':
    unittest.main()
