"""Receive-only manual yaw/encoder reference trial, no CTL writes."""
import argparse
import csv
import json
import math
import statistics as st
import time
from collections import Counter
from pathlib import Path

from audit_tel2_clock import checked_frame
from bench_v114b2 import sample

# Verified from Bosch_update/Core/Inc/encoder.h in V11.4B.2.
METRES_PER_COUNT = (13/38) * 2*math.pi*(0.065/2)/(11*4*19)


def delta(a, b):
    return (a-b) & 0xffffffff


def signed_delta(a, b):
    return ((a-b+2**31) % 2**32)-2**31


def unwrap(values):
    out = [values[0]]
    for a, b in zip(values, values[1:]):
        out.append(out[-1]+(b-a+180)%360-180)
    return out


def integrate(rows, key, timestamp, bias=0):
    out = 0.
    for a,b in zip(rows,rows[1:]):
        dt = delta(b[timestamp],a[timestamp])/1000
        if not 0 < dt <= .1:
            raise ValueError(f"bad {timestamp} interval: {dt}")
        out += ((a[key]+b[key])/2-bias)*dt
    return out


def summarize(rows, mode, ref):
    pre = [i for i,r in enumerate(rows) if r["stage"]=="baseline"]
    move = [i for i,r in enumerate(rows) if r["stage"]=="motion"]
    post = [i for i,r in enumerate(rows) if r["stage"]=="settle"]
    if min(map(len,(pre,move,post))) < 50:
        raise ValueError("insufficient stage coverage")
    # Full baseline and settle must be stationary, except up to first second
    # of settle (hand placement). Take medians of final 2 s at both endpoints.
    first = [rows[i] for i in pre[-50:]]
    last = [rows[i] for i in post[-50:]]
    if any(r["speed"] != 0 or r["delta_ticks"] != 0 for r in first+last):
        raise ValueError("encoder moving at endpoint")
    if any(abs(r["gz"]) > 2 for r in first+last):
        raise ValueError("yaw still moving at endpoint")
    if any(r["total_ticks"] != first[0]["total_ticks"] for r in first) or any(
            r["total_ticks"] != last[0]["total_ticks"] for r in last):
        raise ValueError("encoder endpoint count changed")
    yaw = unwrap([r["yaw"] for r in rows])
    start_yaw = st.median([yaw[i] for i in pre[-50:]])
    end_yaw = st.median([yaw[i] for i in post[-50:]])
    # Baseline gyro bias is estimated from stationary pre-motion samples.
    bias = st.mean([r["gz"] for r in first])
    trial = rows[pre[-1]:post[-1]+1]
    gz_integrated = integrate(trial, "gz", "imu_ms", bias)
    counts = signed_delta(last[0]["total_ticks"], first[0]["total_ticks"])
    distance = counts*METRES_PER_COUNT
    velocity_integrated = integrate(trial, "speed", "enc_ms")
    out = dict(mode=mode, reference=ref, reference_units="deg" if mode=="yaw" else "m",
               samples=len(rows), yaw_delta_deg=end_yaw-start_yaw,
               yaw_peak_to_peak_deg=max(yaw)-min(yaw),
               gyro_z_bias_dps=bias, gyro_z_integral_deg=gz_integrated,
               encoder_counts_signed=counts, metres_per_count=METRES_PER_COUNT,
               encoder_distance_m=distance, velocity_integral_m=velocity_integrated,
               calibration_counts=dict(Counter(f"{r['cal']:02X}" for r in rows)),
               max_abs_speed_mps=max(abs(r["speed"]) for r in rows),
               max_abs_gyro_z_dps=max(abs(r["gz"]) for r in rows))
    value = end_yaw-start_yaw if mode=="yaw" else distance
    out["magnitude_error"] = abs(value)-ref
    out["magnitude_error_pct"] = 100*(abs(value)-ref)/ref
    if mode=="yaw":
        out["gyro_magnitude_error_deg"] = abs(gz_integrated)-ref
    else:
        out["velocity_distance_minus_count_m"] = velocity_integrated-distance
        out["reference_metres_per_count"] = ref/abs(counts) if counts else None
    return out


def capture(port, rawfile, csvfile, motion_seconds):
    stages = [("baseline", 5, "HOLD STILL"),
              ("motion", motion_seconds, "MOVE NOW, then stop at the reference mark"),
              ("settle", 5, "STOP MOVING and hold still")]
    pending = b""
    locked = False
    rows = []
    writer = None
    prev = None
    counts = Counter()
    # Receive-only warmup to discard stale VCP data. Do not reset or write serial.
    def read(stage, duration):
        nonlocal pending,prev,writer,locked
        deadline = time.monotonic()+duration
        while time.monotonic()<deadline:
            chunk = port.read_until(size=512)
            if not chunk:
                continue
            h = time.monotonic()
            rawfile.write(json.dumps(dict(host_s=h,stage=stage,hex=chunk.hex()))+"\n")
            pending += chunk
            while b"\n" in pending:
                line,pending = pending.split(b"\n",1)
                local = Counter()
                kind,f=checked_frame(line,local)
                if not locked:
                    continue
                counts.update(local)
                if local["crc_errors"] or local["malformed_packets"]:
                    raise RuntimeError("TEL2 CRC/layout error after sync")
                if kind!="tel":
                    continue
                r=sample(f)
                if r["flags"]&3 != 3 or r["system_status"]!=5 or r["system_error"]!=0:
                    raise RuntimeError("invalid sensor/fusion")
                if r["pwm"]!=0 or r["servo"]!=75:
                    raise RuntimeError("unexpected actuator setpoint")
                if prev and (delta(r["seq"],prev["seq"])!=1 or
                        not 0<delta(r["imu_ms"],prev["imu_ms"])<=100 or
                        not 0<delta(r["enc_ms"],prev["enc_ms"])<=100):
                    raise RuntimeError("telemetry gap/reset/timestamp discontinuity")
                prev=r
                r["stage"]=stage
                r["host_s"]=h
                if writer is None:
                    writer=csv.DictWriter(csvfile,fieldnames=list(r))
                    writer.writeheader()
                writer.writerow(r)
                rows.append(r)
            if len(pending)>1024:
                raise RuntimeError("overlong serial record")
    print("Synchronizing 3 seconds; keep vehicle still",flush=True)
    read("sync",3)
    locked=True
    for stage,sec,msg in stages:
        print(f"{stage.upper()}: {msg} ({sec} s)",flush=True)
        n=len(rows)
        read(stage,sec)
        if len(rows)-n < sec*23:
            raise RuntimeError("insufficient live telemetry")
    return rows


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",default="/dev/ttyACM0")
    p.add_argument("--mode",choices=("yaw","encoder"),required=True)
    p.add_argument("--reference",type=float,required=True,help="positive angle deg or distance m")
    p.add_argument("--motion-seconds",type=int,default=15)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    if not math.isfinite(a.reference) or not 0<a.reference<=(180 if a.mode=="yaw" else 3):
        p.error("reference must be positive, <=180 deg or <=3 m")
    if not 10<=a.motion_seconds<=60:
        p.error("motion-seconds 10..60")
    import serial,fcntl,termios
    a.out.mkdir(parents=True,exist_ok=False)
    report=dict(mode=a.mode,status="FAIL")
    try:
        with (a.out/"serial.jsonl").open("x") as raw, (a.out/"telemetry.csv").open("x") as cf, serial.Serial(
                a.port,115200,timeout=.05,exclusive=True) as port:
            fcntl.flock(port.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
            fcntl.ioctl(port.fileno(),termios.TIOCEXCL)
            rows=capture(port,raw,cf,a.motion_seconds)
            report.update(summarize(rows,a.mode,a.reference))
            # Valid capture, not a metrological pass. Compare reported error separately.
            report["status"]="VALID_CAPTURE"
    except (Exception,KeyboardInterrupt) as e:
        report.update(status="FAIL",error=str(e) or type(e).__name__)
    (a.out/"report.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report,indent=2))
    return 0 if report["status"]=="VALID_CAPTURE" else 2


if __name__=="__main__":
    raise SystemExit(main())
