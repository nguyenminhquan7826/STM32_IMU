"""Read-only timing audit. No CTL commands or changes to MCU time."""
import argparse
import binascii
import csv
import json
from collections import Counter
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


# V11.4A: optional diagnostic mode; the original strict audit is unchanged.
# Raw records contain exact bytes and CLOCK_MONOTONIC_RAW read-completion
# timestamps; these are host observation times, not wire arrival times.
def capture_chunks(device, seconds, path):
    import serial
    import termios
    import fcntl
    with path.open('x', encoding='utf-8') as log, serial.Serial(
            device, 115200, timeout=0.25, exclusive=True) as port:
        fcntl.flock(port.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            chunk = port.read_until(size=512)
            host = time.clock_gettime(time.CLOCK_MONOTONIC_RAW)
            log.write(json.dumps({'host_s': host, 'hex': chunk.hex()}) + '\n')
            yield host, chunk


def replay_chunks(path):
    with path.open(encoding='utf-8') as log:
        for line in log:
            record = json.loads(line)
            yield float(record['host_s']), bytes.fromhex(record['hex'])


def u32(value):
    n = int(value)
    if not 0 <= n <= 0xffffffff:
        raise ValueError('not uint32')
    return n


def checked_frame(line, counts):
    # Do not silently recover a later marker inside a damaged record.
    # Every rejected TEL2 candidate remains in the exact raw capture.
    if not line.startswith((b'TEL,2,', b'UARTDIAG,1,')):
        counts['other_lines'] += 1
        return None, None
    kind = 'tel' if line.startswith(b'TEL,2,') else 'diag'
    body, _, crc = line.rstrip(b'\r\n').rpartition(b',')
    if len(crc) != 4 or crc.upper() != b'%04X' % binascii.crc_hqx(body, 65535):
        counts['crc_errors' if kind == 'tel' else 'diag_crc_errors'] += 1
        return None, None
    f = body.split(b',')
    try:
        if kind == 'tel':
            if len(f) != 28:
                raise ValueError('field count')
            for k in (2, 3, 4, 5, 11, 12, 23, 24, 25, 26, 27):
                u32(f[k])
            for k in (6, 7, 9, 10, 18):
                int(f[k])
            int(f[17], 16)
            for k in (8, 13, 14, 15, 16, 19, 20, 21, 22):
                if not math.isfinite(float(f[k])):
                    raise ValueError('non-finite field')
        else:
            if len(f) != 16:
                raise ValueError('field count')
            for x in f[2:]:
                u32(x)
    except (ValueError, OverflowError):
        counts['malformed_packets' if kind == 'tel' else 'diag_malformed'] += 1
        return None, None
    return kind, f


def diagnostic(chunks):
    counts = Counter()
    segments, current = [], []
    pending = bytearray()
    discard = False
    gaps, diag_drops = [], []
    first_host = last_host = last_tel = first_tel = None
    last_diag = None
    events = []

    def split():
        nonlocal current
        if current:
            segments.append(current)
            current = []

    def event(label, host, detail):
        counts[label] += 1
        if len(events) < 30:
            events.append((label, host, detail))

    for host, chunk in chunks:
        if not math.isfinite(host):
            raise ValueError('Invalid host timestamp in capture')
        if first_host is None:
            first_host = host
        if last_host is not None and host < last_host:
            event('host_clock_reversals', host, 'read timestamp reversed')
            split()
            last_tel = None
            last_diag = None
        last_host = host
        if not chunk:
            counts['read_timeouts'] += 1
            continue
        # read_until can time out mid-line: preserve partial data until LF.
        # Split on LF only (CR belongs to the protocol line).
        pieces = chunk.split(b'\n')
        for i, part in enumerate(pieces):
            complete = i < len(pieces)-1
            if not discard:
                pending.extend(part)
                if len(pending) > 512:
                    counts['overlong_lines'] += 1
                    pending.clear()
                    discard = True
            if not complete:
                continue
            if discard:
                discard = False
                continue
            kind, f = checked_frame(bytes(pending), counts)
            pending.clear()
            if kind == 'diag':
                counts['uartdiag_packets'] += 1
                if last_diag is not None:
                    dt = delta(f[2], last_diag[2])
                    dd = delta(f[14], last_diag[14])
                    if 0 < dt <= 3600000 and dd < 0x80000000:
                        diag_drops.append(dd)
                    else:
                        counts['uartdiag_discontinuities'] += 1
                last_diag = f
                continue
            if kind != 'tel':
                continue
            counts['received_packets'] += 1
            if int(f[10]) or int(f[7]) or float(f[8]) != 0:
                raise ValueError('Bench audit requires stationary encoder and zero PWM')
            if first_tel is None:
                first_tel = host
            if last_tel is not None and host >= last_tel:
                gaps.append((host-last_tel)*1000)
            last_tel = host

            if current:
                h, a = current[-1]
                step = delta(f[2], a[2])
                if step == 0 and f == a:
                    event('duplicate_packets', host, f'seq={int(f[2])}')
                    continue
                tx_step = delta(f[3], a[3])
                if (step == 0 or step >= 0x80000000 or tx_step > 3600000
                        or step > tx_step + 1):
                    event('sequence_discontinuities', host,
                          f'seq={int(a[2])}->{int(f[2])}, tx_ms={int(a[3])}->{int(f[3])}')
                    split()
                elif step > 1:
                    # Sequence advances before queueing TX; a gap identifies
                    # missing records, not the location of the loss.
                    counts['missing_packets'] += step-1
                    event('gap_events', host, f'seq={int(a[2])}->{int(f[2])}, missing={step-1}')
                if current and host <= h:
                    event('host_timestamp_anomalies', host, 'non-increasing frame timestamp')
                    split()
                if current and any(not 0 < delta(f[k], a[k]) <= 3600000 for k in (3, 5, 12)):
                    event('mcu_timestamp_anomalies', host, f'seq={int(f[2])}')
                    split()
            counts['fusion_faults'] += int(int(f[26]) != 5 or int(f[27]) != 0)
            if f[24] != f[12]:
                event('imu_timestamp_mismatches', host, f'seq={int(f[2])}')
                split()
                continue
            current.append((host, f))
    if pending or discard:
        counts['partial_tail'] += 1
    split()
    print('V11.4A TEL2 diagnostic (receive only)')
    keys = ('received_packets', 'missing_packets', 'gap_events', 'duplicate_packets',
            'crc_errors', 'malformed_packets', 'sequence_discontinuities',
            'host_clock_reversals', 'host_timestamp_anomalies', 'mcu_timestamp_anomalies',
            'imu_timestamp_mismatches', 'fusion_faults', 'overlong_lines', 'partial_tail',
            'other_lines', 'read_timeouts', 'uartdiag_packets', 'diag_crc_errors',
            'diag_malformed', 'uartdiag_discontinuities')
    for key in keys:
        print(f'{key}={counts[key]}')
    unique = counts['received_packets']-counts['duplicate_packets']
    expected = unique+counts['missing_packets']
    print(f'observed_sequence_loss_pct={100*counts["missing_packets"]/expected:.4f}'
          if expected else 'observed_sequence_loss_pct=NA')
    if gaps:
        ordered = sorted(gaps)
        print(f'max_packet_gap_ms={max(gaps):.3f} p99_packet_gap_ms={ordered[math.ceil(.99*len(gaps))-1]:.3f}')
    if first_tel is not None:
        print(f'first_tel_delay_ms={(first_tel-first_host)*1000:.3f} '
              f'tail_silence_ms={(last_host-last_tel)*1000:.3f}' if last_tel is not None
              else 'tail_silence_ms=NA')
    print(f'uartdiag_tx_drop_delta={sum(diag_drops)} intervals={len(diag_drops)}'
          if diag_drops else 'uartdiag_tx_drop_delta=NA (need consecutive valid UARTDIAG)')
    for label, host, detail in events:
        print(f'event={label} host_s={host:.6f} {detail}')
    print(f'clock_segments={len(segments)}')
    estimates = []
    for i, pts in enumerate(segments):
        duration = pts[-1][0]-pts[0][0]
        if len(pts) < 250 or duration < 10:
            continue
        try:
            tx, enc, imu = (ratio(pts, k) for k in (3, 5, 12))
        except ValueError:
            continue
        if not all(math.isfinite(v) and v > 0 for v in (tx, enc, imu)):
            continue
        fms = [delta(f[24], f[23]) for _, f in pts]
        print(f'segment={i+1} samples={len(pts)} duration_s={duration:.3f} '
              f'host_per_mcu tx={tx:.7f} enc={enc:.7f} imu={imu:.7f}')
        print(f'MCU rate vs host={(1/tx-1)*100:+.3f}% '
              f'clock_drift_ppm={(1/tx-1)*1e6:+.0f} '
              f'I2C median/max={statistics.median(fms)}/{max(fms)} ms')
        print('enc_dt_ms', sorted({int(f[25]) for _,f in pts}),
              'max_enc_age_ms', max(delta(f[3],f[5]) for _,f in pts),
              'max_imu_age_from_start_ms', max(delta(f[3],f[23]) for _,f in pts))
        estimates.append((tx, enc, imu))
    bad_keys = ('missing_packets', 'duplicate_packets', 'crc_errors', 'malformed_packets',
                'sequence_discontinuities', 'host_clock_reversals', 'host_timestamp_anomalies',
                'mcu_timestamp_anomalies', 'imu_timestamp_mismatches', 'fusion_faults',
                'overlong_lines', 'partial_tail')
    degraded = (not estimates or any(counts[k] for k in bad_keys)
                or any(counts[k] for k in ('diag_crc_errors', 'diag_malformed', 'uartdiag_discontinuities'))
                or sum(diag_drops) > 0 or (gaps and max(gaps) >= 80)
                or (last_tel is not None and last_host-last_tel >= .080))
    print('diagnostic_status=' + ('DEGRADED' if degraded else 'CLEAN_CAPTURE'))
    return counts, estimates, degraded


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='*', type=Path)
    parser.add_argument('--bench', help='stationary, motor and servo disconnected, requires pyserial')
    parser.add_argument('--seconds', type=int, default=120)
    parser.add_argument('--diagnostic', action='store_true', help='loss-aware stationary audit')
    parser.add_argument('--raw-capture', type=Path, help='new JSONL output (never overwrite)')
    parser.add_argument('--replay', type=Path, help='offline replay of diagnostic capture')
    args = parser.parse_args()
    if args.replay:
        if args.runs or args.bench or args.raw_capture:
            parser.error('--replay cannot be combined with runs, --bench or --raw-capture')
        raise SystemExit(2 if diagnostic(replay_chunks(args.replay))[2] else 0)
    if args.diagnostic:
        if not args.bench or args.runs or not args.raw_capture or not 10 <= args.seconds <= 3600:
            parser.error('--diagnostic requires --bench, --raw-capture and 10..3600 seconds')
        raise SystemExit(2 if diagnostic(capture_chunks(args.bench, args.seconds, args.raw_capture))[2] else 0)
    if args.raw_capture:
        parser.error('--raw-capture requires --diagnostic')
    if bool(args.runs) == bool(args.bench):
        parser.error('select either run directories or --bench DEVICE')
    if args.bench:
        audit(bench(args.bench,args.seconds))
    for path in args.runs:
        print(path.name)
        audit(archived(path))
