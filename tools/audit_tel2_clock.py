"""Read-only timing audit. No CTL commands or changes to MCU time."""
import argparse
import binascii
import csv
import math
import statistics
import time
from pathlib import Path


def frames(lines):
    for line in lines:
        # A capture may start mid-frame, or contain ACK and diagnostic lines.
        if b'TEL,2,' not in line:
            continue
        msg = line[line.rfind(b'TEL,2,'):].rstrip(b'\r\n')
        body, _, crc = msg.rpartition(b',')
        if len(crc) != 4 or crc.upper() != b'%04X' % binascii.crc_hqx(body, 65535):
            continue
        f = body.split(b',')
        if len(f) == 28:
            yield f


def archived(path):
    with (path / 'rx.log').open('rb') as stream:
        samples = {(int(f[2]), int(f[5]), int(f[12])): f for f in frames(stream)}
    with (path / 'tracking_states.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['accepted'] == '1':
                key = tuple(int(row[k]) for k in ('packet_seq', 'enc_ms', 'imu_ms'))
                yield float(row['host_s']), samples[key]


def bench(device, seconds):
    # Exclusive, no writes. Logic power only. Stop other serial programs first.
    import serial
    import termios
    import fcntl
    with serial.Serial(device, 115200, timeout=0.25, exclusive=True) as port:
        fcntl.flock(port.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            line = port.read_until(size=512)
            host = time.clock_gettime(time.CLOCK_MONOTONIC_RAW)
            for f in frames([line]):
                if int(f[10]) or int(f[7]) or float(f[8]) != 0:
                    raise ValueError("Bench audit requires stationary encoder and zero PWM")
                yield host, f


def delta(a, b):
    return (int(a)-int(b)) & 0xffffffff


def ratio(points, col):
    x = [delta(f[col], points[0][1][col]) * .001 for _, f in points]
    y = [h-points[0][0] for h, _ in points]
    if any(b <= a for a, b in zip(x, x[1:])) or x[-1] > 3600:
        raise ValueError("Duplicate timestamps, reboot or capture longer than 1 h")
    mx, my = statistics.mean(x), statistics.mean(y)
    return sum((a-mx)*(b-my) for a,b in zip(x,y))/sum((a-mx)**2 for a in x)


def audit(source):
    pts = list(source)
    if len(pts) < 250 or pts[-1][0]-pts[0][0] < 10:
        raise ValueError("Need at least 250 valid TEL2 samples and 10 s")
    for (h,a),(t,b) in zip(pts,pts[1:]):
        if t <= h or delta(b[2],a[2]) != 1:
            raise ValueError("Non-monotonic host time or missing TEL2 packet")
    tx, enc, imu = (ratio(pts,k) for k in (3,5,12))
    if not all(math.isfinite(v) and v > 0 for v in (tx,enc,imu)):
        raise ValueError("Invalid clock slope")
    fms = [delta(f[24],f[23]) for _,f in pts]
    if any(f[24] != f[12] for _,f in pts):
        raise ValueError("IMU timestamp mismatch")
    print(f"samples={len(pts)} host_per_mcu tx={tx:.7f} enc={enc:.7f} imu={imu:.7f}")
    print(f"MCU rate vs host={(1/tx-1)*100:+.3f}%  I2C median/max={statistics.median(fms)}/{max(fms)} ms")
    print("enc_dt_ms", sorted({int(f[25]) for _,f in pts}),
          "max_enc_age_ms",max(delta(f[3],f[5]) for _,f in pts),
          "max_imu_age_from_start_ms",max(delta(f[3],f[23]) for _,f in pts),
          "fusion_faults",sum(int(f[26])!=5 or int(f[27])!=0 for _,f in pts))
    return tx,enc,imu


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='*', type=Path)
    parser.add_argument('--bench', help='stationary, motor and servo disconnected, requires pyserial')
    parser.add_argument('--seconds', type=int, default=120)
    args = parser.parse_args()
    if bool(args.runs) == bool(args.bench):
        parser.error('select either run directories or --bench DEVICE')
    if args.bench:
        audit(bench(args.bench,args.seconds))
    for path in args.runs:
        print(path.name)
        audit(archived(path))
