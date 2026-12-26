"""Offline fake serial/time, and actual C command parser for zero-speed wire."""
import binascii
import io
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"tools"))
import bench_v114b2 as b


def frame(body):
    return body + b",%04X\r\n" % binascii.crc_hqx(body, 65535)


class FakePort:
    def __init__(self, discard_first=False, drop_all=False):
        self.t = 0
        self.seq = 0
        self.next_tel = .04
        self.last = 0
        self.armed = 0
        self.servo = 75
        self.reply = []
        self.sent = []
        self.timed_out = False
        self.discard_first = discard_first
        self.drop_all = drop_all

    def monotonic(self):
        return self.t

    def read_until(self, size):
        self.t += .01
        if self.armed and self.t-self.last >= .3:
            self.armed = 0
            self.servo = 75
            self.timed_out = True
        if self.reply:
            return self.reply.pop(0)
        if self.t < self.next_tel:
            return b""
        self.next_tel += .04
        self.seq += 1
        ms = self.seq*40
        return frame(f"TEL,2,{self.seq},{ms},0,{ms},0,0,0,{self.servo},0,0,{ms},0,0,0,0,FF,3,0,0,0,0,{ms-6},{ms},10,5,0".encode())

    def write(self, data):
        self.sent.append(data)
        body = data.rstrip().rsplit(b",", 1)[0]
        assert data == frame(body)
        _, _, seq, verb, speed, angle = body.decode().split(",")
        assert float(speed) == 0
        if self.drop_all or self.discard_first:
            self.discard_first = False
            return len(data)
        result = 0
        if verb == "ARM":
            self.armed = 1
            self.last = self.t
        elif verb == "STOP":
            self.armed = 0
            self.servo = 75
        elif self.armed:
            self.servo = int(angle)
            self.last = self.t
        else:
            result = 3
        self.reply.append(frame(f"ACK,1,{seq},{self.armed},{result},{int(self.t*1000)},{seq}".encode()))
        return len(data)


class BenchTest(unittest.TestCase):
    def test_wire_actual_c(self):
        with tempfile.TemporaryDirectory() as d:
            exe = Path(d)/"wire"
            subprocess.run(["gcc", "-std=c11", "-I"+str(ROOT/"Bosch_update/Core/Inc"),
                            str(ROOT/"tests/test_command_wire.c"),
                            str(ROOT/"Bosch_update/Core/Src/command_guard.c"), "-o", str(exe)], check=True)
            data = b.wire(1,"ARM",75)+b.wire(2,"RUN",65)+b.wire(3,"STOP",75)
            r = subprocess.run([str(exe)],input=data,capture_output=True,check=True)
            self.assertEqual([b.ack(l)[1:3] for l in r.stdout.splitlines()],[(1,0),(1,0),(0,0)])

    def test_servo_plan(self):
        port = FakePort()
        bench = b.Bench(port,io.StringIO(),io.StringIO())
        with patch.object(b.time,"monotonic",port.monotonic):
            bench.synchronize()
            bench.servo()
        self.assertTrue(port.timed_out)
        self.assertFalse(port.armed)
        self.assertEqual(port.servo,75)
        self.assertEqual(bench.counts["ARM"],2)
        self.assertEqual(bench.counts["STOP"],4)
        self.assertTrue(all(float(x.split(b",")[4]) == 0 for x in port.sent))
        self.assertTrue({65,75,85}.issubset({r["servo"] for r in bench.rows}))

    def test_first_stop_discard_then_resync(self):
        port = FakePort(discard_first=True)
        bench = b.Bench(port,io.StringIO(),io.StringIO())
        with patch.object(b.time,"monotonic",port.monotonic):
            bench.synchronize()
            bench.servo()
        self.assertEqual(bench.initial_stop_timeouts,1)
        self.assertEqual([d.split(b",")[3] for d in port.sent[:4]],
                         [b"STOP",b"STOP",b"STOP",b"ARM"])

    def test_no_arm_without_confirmed_stop(self):
        port = FakePort(drop_all=True)
        bench = b.Bench(port,io.StringIO(),io.StringIO())
        with patch.object(b.time,"monotonic",port.monotonic):
            bench.synchronize()
            with self.assertRaises(b.AckTimeout):
                bench.servo()
        self.assertEqual([d.split(b",")[3] for d in port.sent], [b"STOP",b"STOP"])

    def test_stationary_no_writes(self):
        port = FakePort()
        bench = b.Bench(port,io.StringIO(),io.StringIO())
        with patch.object(b.time,"monotonic",port.monotonic):
            bench.synchronize()
            bench.pump(3)
        self.assertEqual(port.sent,[])
        self.assertAlmostEqual(b.summarize(bench.rows)["yaw_change_deg"],0)

    def test_wrap_and_validation(self):
        port = FakePort()
        bench = b.Bench(port,io.StringIO(),io.StringIO())
        with patch.object(b.time,"monotonic",port.monotonic):
            bench.synchronize()
        a, c = [dict(bench.rows[i]) for i in (0,1)]
        a["yaw"],c["yaw"]=359.9,.1
        self.assertAlmostEqual(b.summarize([a,c])["yaw_change_deg"],.2)
        a["pwm"]=1
        self.assertFalse(b.healthy(a))
        with self.assertRaises(ValueError):
            b.wire(1,"ARM",85)
        with self.assertRaises(ValueError):
            b.ack(b"ACK,1,1,1,0,0,1,0000")


if __name__ == "__main__":
    unittest.main()
