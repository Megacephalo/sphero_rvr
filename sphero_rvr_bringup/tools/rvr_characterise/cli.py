"""Command-line entry point: rvr_characterise <command> [options]."""

import argparse
import json
import sys

from . import calibration, commands as c
from .link import Link, RequestTimeout
from .protocol import error_name
from .session import Session


def straight(speed, seconds):
    return lambda t: (speed, speed) if t < seconds else (0.0, 0.0)


def out_and_back(speed, seconds):
    def profile(t):
        if t < seconds:
            return (speed, speed)
        if t < 2 * seconds:
            return (-speed, -speed)
        return (0.0, 0.0)
    return profile


def spin(speed, seconds):
    return lambda t: (-speed, speed) if t < seconds else (0.0, 0.0)


def single_pulse(speed):
    sent = []

    def profile(t):
        if sent:
            return None
        sent.append(t)
        return (speed, speed)
    return profile


def _byte(text):
    value = int(text, 0)
    if not 0 <= value <= 0xFF:
        raise argparse.ArgumentTypeError('must be a byte')
    return value


def _period(text):
    value = int(text)
    if value < c.MIN_STREAM_PERIOD_MS:
        raise argparse.ArgumentTypeError(f'must be >= {c.MIN_STREAM_PERIOD_MS} ms')
    return value


def parser():
    ap = argparse.ArgumentParser(prog='rvr_characterise', description=__doc__)
    ap.add_argument('--port', default='/dev/ttyTHS1')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--nordic', type=_byte, default=c.NORDIC)
    ap.add_argument('--st', type=_byte, default=c.ST)
    ap.add_argument('--source', type=_byte, default=None)
    ap.add_argument('--tap', help='write raw TX/RX bytes to this file')
    sub = ap.add_subparsers(dest='command', required=True)

    sub.add_parser('probe', help='send wake with the given addressing and print the reply')

    def recording(name, help_text):
        p = sub.add_parser(name, help=help_text)
        p.add_argument('--csv', required=True)
        p.add_argument('--period', type=_period, default=33)
        p.add_argument('--seconds', type=float, default=10.0)
        p.add_argument('--speed', type=float, default=0.2)
        p.add_argument('--drive-seconds', type=float, default=2.5)
        return p

    recording('record', 'stream while stationary')
    recording('out-and-back', 'drive forward then back the same time')
    recording('straight', 'drive straight forward')
    recording('spin', 'rotate in place counter-clockwise')
    recording('timeout-check', 'send one drive command, then stop sending')

    calib = sub.add_parser('calibrate', help='compute calibration from recordings (no robot)')
    calib.add_argument('--out-and-back', nargs='+', required=True, metavar='CSV')
    calib.add_argument('--straight', nargs='*', default=[], metavar='CSV:METRES',
                       help='straight runs with the tape-measured distance')
    calib.add_argument('--spin', nargs='*', default=[], metavar='CSV:TURNS',
                       help='in-place spins with the externally counted number of turns')
    calib.add_argument('--wheel-radius', type=float, default=0.033,
                       help='nominal radius used when no straight runs are given')
    calib.add_argument('--wheel-separation', type=float, default=0.18,
                       help='nominal separation used when no spins are given')
    calib.add_argument('--output', required=True)
    return ap


PROFILES = {
    'record': lambda a: None,
    'straight': lambda a: straight(a.speed, a.drive_seconds),
    'out-and-back': lambda a: out_and_back(a.speed, a.drive_seconds),
    'spin': lambda a: spin(a.speed, a.drive_seconds),
    'timeout-check': lambda a: single_pulse(a.speed),
}


def _pairs(items):
    out = []
    for item in items:
        path, _, value = item.rpartition(':')
        out.append((path, float(value)))
    return out


def run_calibration(args):
    tpm = calibration.ticks_per_metre_from_out_and_back(args.out_and_back)
    tpr = calibration.ticks_per_revolution(tpm, args.wheel_radius)
    radius = (calibration.effective_wheel_radius(_pairs(args.straight), tpr.value)
              if args.straight else calibration.Estimate(args.wheel_radius, 0.0, 0))
    try:
        separation = (calibration.wheel_separation(_pairs(args.spin), tpm.value)
                      if args.spin else calibration.Estimate(args.wheel_separation, 0.0, 0))
    except calibration.NotOnFloor as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    data = calibration.write_calibration(args.output, tpr, radius, separation)
    print(json.dumps(data, indent=2))
    return 0


def main(argv=None):
    args = parser().parse_args(argv)
    if args.command == 'calibrate':
        return run_calibration(args)
    import serial  # imported lazily so the pure modules stay testable without pyserial
    addr = c.Addressing(nordic=args.nordic, st=args.st, source=args.source)
    tap = open(args.tap, 'ab') if args.tap else None
    try:
        with serial.Serial(args.port, args.baud, timeout=0.005) as port:
            link = Link(port, tap=tap)
            if args.command == 'probe':
                try:
                    resp = link.request(lambda s: c.wake(s, addr))
                except RequestTimeout as exc:
                    print(json.dumps({'ok': False, 'error': str(exc)}))
                    return 1
                print(json.dumps({'ok': resp.error == 0, 'error': error_name(resp.error),
                                  'target': resp.target, 'source': resp.source}))
                return 0
            summary = Session(link, addr=addr).record(
                duration=args.seconds, period_ms=args.period, csv_path=args.csv,
                drive=PROFILES[args.command](args))
            print(json.dumps(summary, indent=2))
            return 0
    finally:
        if tap:
            tap.close()


if __name__ == '__main__':
    sys.exit(main())
