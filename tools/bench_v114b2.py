"""V11.4B.2 Pi bench: receive-only IMU or zero-speed servo/STOP/watchdog test."""
import argparse
import binascii
import csv
import json
import statistics
import time
from collections import Counter
from pathlib import Path

from audit_tel2_clock import checked_frame


def wire(seq, verb, angle):
    if verb not in ("ARM", "RUN", "STOP") or angle not in (65, 75, 85):
        raise ValueError("unsupported bench command")
    if verb != "RUN" and angle != 75:
        raise ValueError("ARM/STOP require center")
    body = f"CTL,1,{seq & 0xffffffff},{verb},0.0000,{angle}".encode()
    return body + b",%04X\r\n" % binascii.crc_hqx(body, 65535)


def ack(line):
    body, _, crc = line.rstrip(b"\r\n").rpartition(b",")
    if crc.upper() != b"%04X" % binascii.crc_hqx(body, 65535):
        raise ValueError("ACK CRC")
    f = body.split(b",")
    if f[:2] != [b"ACK", b"1"] or len(f) != 7:
        raise ValueError("ACK layout")
    return tuple(map(int, f[2:]))  # seq, armed, result, timestamp, last_seq


def sample(f):
    return dict(seq=int(f[2]), tx_ms=int(f[3]), enc_seq=int(f[4]),
                enc_ms=int(f[5]), total_ticks=int(f[6]), delta_ticks=int(f[7]),
                speed=float(f[8]), servo=int(f[9]), pwm=int(f[10]),
                imu_seq=int(f[11]), imu_ms=int(f[12]), ax=float(f[13]),
                ay=float(f[14]), gz=float(f[15]), yaw=float(f[16]),
                cal=int(f[17], 16), flags=int(f[18]), gx=float(f[19]),
                gy=float(f[20]), roll=float(f[21]), pitch=float(f[22]),
                read_start_ms=int(f[23]), read_end_ms=int(f[24]),
                enc_dt_ms=int(f[25]), system_status=int(f[26]), system_error=int(f[27]))


def healthy(s):
    return (s["flags"] & 3 == 3 and s["system_status"] == 5
            and s["system_error"] == 0 and s["pwm"] == 0
            and s["speed"] == 0 and s["delta_ticks"] == 0)


def summarize(rows):
    if len(rows) < 2:
        raise ValueError("not enough telemetry")
    yaw = [rows[0]["yaw"]]
    for a, b in zip(rows, rows[1:]):
        yaw.append(yaw[-1] + (b["yaw"] - a["yaw"] + 180) % 360 - 180)
    secs = ((rows[-1]["tx_ms"] - rows[0]["tx_ms"]) & 0xffffffff) / 1000
    if secs <= 0:
        raise ValueError("invalid interval")
    report = dict(samples=len(rows), duration_s=secs,
                  yaw_change_deg=yaw[-1]-yaw[0],
                  yaw_span_deg=max(yaw)-min(yaw),
                  yaw_endpoint_drift_deg_min=(yaw[-1]-yaw[0])*60/secs,
                  calibration_counts=dict(Counter(f"{r['cal']:02X}" for r in rows)),
                  encoder_tick_change=rows[-1]["total_ticks"]-rows[0]["total_ticks"])
    for name in ("gx", "gy", "gz", "ax", "ay", "roll", "pitch"):
        v = [r[name] for r in rows]
        report[name] = dict(mean=statistics.mean(v), std=statistics.pstdev(v),
                            minimum=min(v), maximum=max(v))
    return report


class AckTimeout(RuntimeError):
    pass


class Bench:
    def __init__(self, port, raw, csvfile):
        self.port, self.raw, self.csvfile = port, raw, csvfile
        self.pending = b""
        self.seq = 0
        self.last = None
        self.locked = False
        self.rows = []
        self.writer = None
        self.stage = "sync"
        self.acks = {}
        self.counts = Counter()
        self.initial_stop_timeouts = 0
        self.diag = []

    def log(self, direction, data):
        self.raw.write(json.dumps(dict(host_s=time.monotonic(), direction=direction,
                                       stage=self.stage, hex=data.hex())) + "\n")
        self.raw.flush()

    def pump(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            data = self.port.read_until(size=512)
            if not data:
                continue
            self.log("rx", data)
            self.pending += data
            while b"\n" in self.pending:
                line, self.pending = self.pending.split(b"\n", 1)
                if line.startswith(b"ACK,"):
                    try:
                        a = ack(line)
                        self.acks[a[0]] = a
                    except ValueError:
                        if self.locked:
                            raise
                    continue
                counts = Counter()
                kind, f = checked_frame(line, counts)
                if kind == "diag":
                    self.diag.append(tuple(map(int, f[2:])))
                    continue
                if kind != "tel":
                    if self.locked and (counts["crc_errors"] or counts["malformed_packets"]):
                        raise RuntimeError("TEL CRC/layout error after sync")
                    continue
                s = sample(f)
                if not self.locked:
                    self.last = s
                    continue
                if not healthy(s):
                    raise RuntimeError("sensor invalid or unexpected encoder/PWM motion")
                if self.last and ((s["seq"]-self.last["seq"]) & 0xffffffff) != 1:
                    raise RuntimeError("TEL sequence gap/reset")
                if self.last and s["total_ticks"] != self.last["total_ticks"]:
                    raise RuntimeError("unexpected encoder movement")
                self.last = s
                s["stage"] = self.stage
                s["host_s"] = time.monotonic()
                if self.writer is None:
                    self.writer = csv.DictWriter(self.csvfile, fieldnames=list(s))
                    self.writer.writeheader()
                self.writer.writerow(s)
                self.rows.append(s)
            if len(self.pending) > 1024:
                raise RuntimeError("overlong serial record")

    def synchronize(self):
        self.pump(2.0)
        if self.last is None or not healthy(self.last) or self.last["servo"] != 75:
            raise RuntimeError("need healthy stationary TEL2 at center")
        self.locked = True
        self.pump(.5)
        if len(self.rows) < 8:
            raise RuntimeError("no stable live telemetry")

    def command(self, verb, angle, armed, result=0):
        self.seq = (self.seq + 1) & 0xffffffff
        data = wire(self.seq, verb, angle)
        self.log("tx", data)
        if self.port.write(data) != len(data):
            raise RuntimeError("short serial write")
        deadline = time.monotonic() + .22
        while self.seq not in self.acks and time.monotonic() < deadline:
            self.pump(.015)
        a = self.acks.pop(self.seq, None)
        if a is None:
            raise AckTimeout(f"missing {verb} ACK seq={self.seq}")
        if a[1:3] != (armed, result):
            raise RuntimeError(f"unexpected {verb} ACK: {a}")
        self.counts[verb] += 1

    def hold(self, angle, seconds=1.2):
        end = time.monotonic() + seconds
        n = len(self.rows)
        while time.monotonic() < end:
            start = time.monotonic()
            self.command("RUN", angle, 1)
            self.pump(max(0, .10 - (time.monotonic()-start)))
        if len(self.rows) - n < int(seconds * 20) or self.last is None or self.last["servo"] != angle:
            raise RuntimeError("servo setpoint not reflected in TEL2")

    def center(self):
        n = len(self.rows)
        self.pump(.6)
        recent = self.rows[n:]
        if len(recent) < 8 or any(r["servo"] != 75 for r in recent[-8:]):
            raise RuntimeError("center not confirmed in telemetry")

    def servo(self):
        # Firmware intentionally discards the first complete line after RX recovery.
        # A missing initial STOP ACK can be retried while disarmed. Never retry
        # ARM/RUN, or a STOP after ARM; every post-sync ACK remains mandatory.
        self.stage = "stop_initial"
        try:
            self.command("STOP", 75, 0)
        except AckTimeout:
            self.initial_stop_timeouts += 1
            self.stage = "stop_resync"
            self.command("STOP", 75, 0)
        self.stage = "stop_confirm"
        self.command("STOP", 75, 0)
        self.center()
        self.stage = "arm"
        self.command("ARM", 75, 1)
        for a in (75, 65, 85):
            self.stage = f"servo_{a}"
            self.hold(a)
        self.stage = "explicit_stop"
        self.command("STOP", 75, 0)
        self.center()
        self.stage = "arm_watchdog"
        self.command("ARM", 75, 1)
        self.hold(65)
        self.stage = "watchdog_silence"
        self.center()  # no writes for >300 ms
        self.stage = "verify_disarmed"
        self.command("RUN", 75, 0, result=3)
        self.command("STOP", 75, 0)
        self.center()

    def emergency_stop(self):
        # Always zero-speed STOP; best effort only, not a physical power cutoff.
        data = wire((self.seq+1)&0xffffffff, "STOP", 75)
        self.log("tx", data)
        self.port.write(data)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("--mode", choices=("stationary", "servo"), required=True)
    p.add_argument("--seconds", type=int, default=120)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--confirm-motor-disconnected", action="store_true")
    a = p.parse_args()
    if not 30 <= a.seconds <= 600:
        p.error("--seconds 30..600")
    if a.mode == "servo" and not a.confirm_motor_disconnected:
        p.error("disconnect motor power and confirm; servo only with wheels lifted")
    import serial
    import fcntl
    import termios
    a.out.mkdir(parents=True, exist_ok=False)
    report = dict(mode=a.mode, status="FAIL")
    try:
        with (a.out/"serial.jsonl").open("x") as raw, (a.out/"telemetry.csv").open("x") as cf, serial.Serial(
                a.port, 115200, timeout=.015, write_timeout=.1, exclusive=True) as port:
            fcntl.flock(port.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
            b = Bench(port, raw, cf)
            try:
                b.synchronize()
                if a.mode == "stationary":
                    b.stage = "stationary"
                    b.pump(a.seconds)
                    stationary = [r for r in b.rows if r["stage"] == "stationary"]
                    report.update(summarize(stationary))
                    if any(r["servo"] != 75 for r in stationary):
                        raise RuntimeError("unexpected servo setpoint")
                    if len(stationary) < a.seconds * 24:
                        raise RuntimeError("insufficient telemetry")
                else:
                    if not b.diag or b.diag[-1][8] != 1:
                        raise RuntimeError("no ready UARTDIAG before ARM")
                    first = b.diag[-1]
                    b.servo()
                    report["ack_counts"] = dict(b.counts)
                    report["samples"] = len(b.rows)
                    report["initial_stop_timeouts"] = b.initial_stop_timeouts
                    # Disarmed diagnostic telemetry arrives once per second.
                    b.stage = "final_diag"
                    n_diag = len(b.diag)
                    b.pump(1.2)
                    if len(b.diag) > n_diag:
                        last = b.diag[-1]
                        # UARTDIAG fields after timestamp: rx bytes, lines,
                        # errors, last_error, rearm_fail, recovery, overflow,
                        # ready, parse, queued, tx, drops, stop_generation.
                        indices = dict(rx_errors=3, rearm_fail=5, rx_recovery=6,
                                       rx_overflow=7, tx_drops=12)
                        report["uartdiag_delta"] = {
                            k: (last[i]-first[i]) & 0xffffffff
                            for k,i in indices.items()}
                        if any(report["uartdiag_delta"].values()) or last[8] != 1:
                            raise RuntimeError("UART fault/drop during bench or RX not ready")
                    else:
                        raise RuntimeError("missing UARTDIAG before/after bench")
                report["status"] = "PASS"
            finally:
                if a.mode == "servo":
                    report["initial_stop_timeouts"] = b.initial_stop_timeouts
                    b.emergency_stop()
    except (Exception, KeyboardInterrupt) as e:
        report.update(status="FAIL", error=str(e) or type(e).__name__)
    (a.out/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2))
    return 0 if report["status"] == "PASS" else 2


if __name__ == "__main__":
    raise SystemExit(main())
