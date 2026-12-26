import binascii
import contextlib
import io
import json
import tempfile
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from audit_tel2_clock import audit, frames, diagnostic, replay_chunks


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


def change(line, changes):
    body = line.rstrip(b'\r\n').rsplit(b',',1)[0].split(b',')
    for k,v in changes.items():
        body[k] = str(v).encode()
    body = b','.join(body)
    return body + b',%04X\r\n' % binascii.crc_hqx(body, 65535)


def diag_line(ms, drops):
    body = b'UARTDIAG,1,' + b','.join(str(v).encode() for v in
            [ms] + [0]*11 + [drops, 0])
    return body + b',%04X\r\n' % binascii.crc_hqx(body, 65535)


class DiagnosticTest(unittest.TestCase):
    def run_diag(self, rows):
        with contextlib.redirect_stdout(io.StringIO()):
            return diagnostic(rows)

    def test_clean_wrap_and_split_line(self):
        rows = list(capture())
        host, line = rows[20]
        rows[20:21] = [(host-.001, line[:40]), (host, line[40:])]
        c, estimates, degraded = self.run_diag(rows)
        self.assertEqual(c['received_packets'], 320)
        self.assertFalse(degraded)
        self.assertAlmostEqual(estimates[0][0], .981, places=7)

    def test_loss_crc_and_duplicate(self):
        rows = list(capture())
        rows[10] = (rows[10][0], rows[10][1].replace(b',75,', b',77,'))
        del rows[20]
        h,line = rows[30]
        rows.insert(31,(h+.001,line))
        c, estimates, degraded = self.run_diag(rows)
        self.assertEqual(c['crc_errors'],1)
        self.assertEqual(c['missing_packets'],2)
        self.assertEqual(c['duplicate_packets'],1)
        self.assertTrue(degraded)
        self.assertAlmostEqual(estimates[0][0],.981,places=7)

    def test_reset_no_huge_loss(self):
        first = list(capture())
        second = [(h+20,change(line,{2:i,3:i*40,5:i*40,12:i*40,
                  23:(i*40-5)&0xffffffff,24:i*40}))
                  for i,(h,line) in enumerate(capture())]
        c, estimates, degraded = self.run_diag(first+second)
        self.assertEqual(c['sequence_discontinuities'],1)
        self.assertEqual(c['missing_packets'],0)
        self.assertEqual(len(estimates),2)
        self.assertTrue(degraded)

    def test_nonmonotonic_and_malformed(self):
        rows = list(capture())
        rows[10] = (rows[9][0], rows[10][1])
        h,line = rows[20]
        rows[20] = (h,change(line,{3:'invalid'}))
        c, estimates, degraded = self.run_diag(rows)
        self.assertEqual(c['host_timestamp_anomalies'],1)
        self.assertEqual(c['malformed_packets'],1)
        self.assertTrue(degraded)

    def test_uartdiag_drop_counter(self):
        rows = list(capture())
        rows += [(1.0,diag_line(1000,4)),(2.0,diag_line(2000,6))]
        rows.sort(key=lambda r:r[0])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            c, estimates, degraded = diagnostic(rows)
        self.assertEqual(c['uartdiag_packets'],2)
        self.assertIn('uartdiag_tx_drop_delta=2 intervals=1',output.getvalue())
        self.assertTrue(degraded)

    def test_replay_and_stationary_guard(self):
        rows = list(capture())
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'capture.jsonl'
            path.write_text(''.join(json.dumps({'host_s':h,'hex':line.hex()})+'\n' for h,line in rows))
            self.assertEqual(list(replay_chunks(path)),rows)
            self.assertFalse(self.run_diag(replay_chunks(path))[2])
        h,line = rows[0]
        with self.assertRaisesRegex(ValueError,'zero PWM'):
            self.run_diag([(h,change(line,{10:1}))])

    def test_no_data_and_partial_tail(self):
        c, estimates, degraded = self.run_diag([(0,b''),(1,b'TEL,2,123')])
        self.assertTrue(degraded)
        self.assertEqual(c['partial_tail'],1)
        self.assertEqual(c['received_packets'],0)
        self.assertFalse(estimates)

if __name__ == '__main__':
    unittest.main()
