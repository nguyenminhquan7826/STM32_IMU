"""Read-only UART bench capture for the V11.4B.0 non-driving probe image."""
import argparse
import time

def main():
    import serial
    import fcntl
    import termios
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bench', default='/dev/ttyACM0')
    p.add_argument('--seconds', type=float, default=20)
    args = p.parse_args()
    if not 2 <= args.seconds <= 120:
        p.error('--seconds must be 2..120')
    count = 0
    with serial.Serial(args.bench, 115200, timeout=.25, exclusive=True) as port:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        start = time.monotonic()
        while time.monotonic()-start < args.seconds:
            data = port.read_until(size=512)
            if data:
                msg = data.decode('ascii', errors='replace').rstrip()
                print(msg, flush=True)
                if msg.startswith('HSEPROBE,1,') and 'probe_only=1' in msg:
                    count += 1
    print(f'probe_records={count} (presence only; review status and live flags)')
    return 0 if count else 2

if __name__ == '__main__':
    raise SystemExit(main())
