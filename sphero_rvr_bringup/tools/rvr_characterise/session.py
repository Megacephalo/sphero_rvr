"""Recording sessions: configure streams, optionally drive, and log encoder samples."""

import time
from typing import Callable, Optional, Tuple

from . import analysis, commands as c, stats, streams
from .link import Link
from .protocol import error_name
from .recorder import CsvRecorder

DriveProfile = Callable[[float], Optional[Tuple[float, float]]]
SESSION_FIELDS = ('host_time', 'core_time_ms', 'left', 'right', 'loc_x', 'loc_y', 'yaw',
                  'decode_errors')


class CommandRejected(RuntimeError):
    """The robot answered a command with an error code."""


class Session:
    """Runs one characterisation recording over a Link."""

    def __init__(self, link: Link, clock: Callable[[], float] = time.monotonic,
                 addr: c.Addressing = c.DEFAULT, command_period: float = 0.05):
        self._link = link
        self._clock = clock
        self._addr = addr
        self._command_period = command_period
        self._layout = streams.Layout({
            1: [streams.IMU],
            2: [streams.LOCATOR, streams.ENCODERS],
            3: [streams.CORE_TIME],
        })

    def _ok(self, build):
        resp = self._link.request(build)
        if resp.error:
            raise CommandRejected(f'DID 0x{resp.did:02x} CID 0x{resp.cid:02x}: '
                                  f'{error_name(resp.error)}')
        return resp

    def record(self, duration: float, period_ms: int, csv_path,
               drive: Optional[DriveProfile] = None, command_timeout_ms: int = 250) -> dict:
        a = self._addr
        latest = {'core': None, 'loc': (None, None), 'yaw': None}
        enc_times, core_times = [], []
        decode_errors = [0]

        with CsvRecorder(csv_path, fields=SESSION_FIELDS) as rec:
            def on_notification(pkt):
                if (pkt.did, pkt.cid) != (c.SENSOR, c.STREAM_DATA_NOTIFY):
                    return
                sample = self._layout.decode(pkt)
                now = self._clock()
                if sample is None:
                    decode_errors[0] += 1
                    return
                if 'CoreTime' in sample:
                    latest['core'] = sample['CoreTime']['ms']
                    core_times.append(now)
                if 'IMU' in sample:
                    latest['yaw'] = sample['IMU']['yaw']
                if 'Locator' in sample:
                    latest['loc'] = (sample['Locator']['x'], sample['Locator']['y'])
                if 'Encoders' in sample:
                    enc_times.append(now)
                    enc = sample['Encoders']
                    rec.write(host_time=f'{now:.6f}', core_time_ms=latest['core'],
                              left=enc['left'], right=enc['right'],
                              loc_x=latest['loc'][0], loc_y=latest['loc'][1],
                              yaw=latest['yaw'], decode_errors=decode_errors[0])

            self._link.on_notification = on_notification
            self._ok(lambda s: c.wake(s, a))
            self._ok(lambda s: c.set_command_timeout(command_timeout_ms, s, a))
            for token, services in ((1, [streams.IMU]),
                                    (2, [streams.LOCATOR, streams.ENCODERS]),
                                    (3, [streams.CORE_TIME])):
                self._ok(lambda s, t=token, sv=services: c.configure_streaming(t, sv, s, a))
            self._ok(lambda s: c.start_streaming(period_ms, s, a))
            try:
                start = self._clock()
                next_cmd = start
                while (now := self._clock()) - start < duration:
                    if drive is not None and now >= next_cmd:
                        speeds = drive(now - start)
                        if speeds is not None:
                            self._link.send(lambda s, v=speeds: c.drive_tank_si(*v, s, addr=a))
                        next_cmd = now + self._command_period
                    self._link.poll()
            finally:
                self._link.send(lambda s: c.drive_tank_si(0.0, 0.0, s, addr=a))
                self._ok(lambda s: c.stop_streaming(s, a))
                self._ok(lambda s: c.clear_streaming(s, a))

        gaps = stats.intervals(enc_times)
        skew = analysis.pairing_skew(enc_times, core_times)
        return {'samples': len(enc_times), 'interval': gaps,
                'pairing_skew_max': max(skew) if skew else None,
                'decode_errors': decode_errors[0],
                'checksum_errors': self._link.decoder.checksum_errors,
                'framing_errors': self._link.decoder.framing_errors}
