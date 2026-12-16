"""Calibrated output boundary. I2C access belongs to the separately supplied backend."""
from dataclasses import dataclass
import math
from typing import Protocol

from joint_names import JOINTS, select_joints



class Backend(Protocol):
    def disable_all(self):
        """Disable all configured outputs; raise if this cannot be confirmed."""

    def write_frame(self, frame):
        """Write a complete tuple of PulseTargets; partial writes must raise."""


@dataclass(frozen=True)
class PulseTarget:
    joint: str
    board: str
    channel: int
    pulse_us: float


@dataclass(frozen=True)
class Calibration:
    joint: str
    board: str
    channel: int
    angles_rad: tuple
    pulses_us: tuple


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def validate_profile(profile, joints=JOINTS):
    """Require the selected named joints; no geometry, wiring or calibration defaults."""
    if not isinstance(profile, dict) or set(profile) != {'joints'}:
        raise ValueError('profile must contain only joints')
    joints = select_joints(joints)
    rows = profile['joints']
    if not isinstance(rows, dict) or set(rows) != set(joints):
        raise ValueError('profile must match selected named joints exactly')
    result, endpoints = [], set()
    for joint in joints:
        row = rows[joint]
        if not isinstance(row, dict) or set(row) != {'board', 'channel', 'angles_rad', 'pulses_us'}:
            raise ValueError(f'{joint}: expected board/channel/angles_rad/pulses_us')
        board, channel = row['board'], row['channel']
        if not isinstance(board, str) or not board.strip() or type(channel) is not int or not 0 <= channel < 16:
            raise ValueError(f'{joint}: invalid symbolic board or PCA9685 channel')
        endpoint = (board, channel)
        if endpoint in endpoints:
            raise ValueError('duplicate board/channel')
        endpoints.add(endpoint)
        angles, pulses = row['angles_rad'], row['pulses_us']
        for values in (angles, pulses):
            if not isinstance(values, (tuple, list)) or len(values) != 3 or not all(number(v) for v in values):
                raise ValueError(f'{joint}: three finite calibration values required')
        if not angles[0] < angles[1] < angles[2]:
            raise ValueError(f'{joint}: angles must increase')
        if not (0 < min(pulses) and (pulses[0] < pulses[1] < pulses[2] or pulses[0] > pulses[1] > pulses[2])):
            raise ValueError(f'{joint}: positive monotonic pulses required')
        result.append(Calibration(joint, board, channel, tuple(angles), tuple(pulses)))
    return tuple(result)


class ActuatorFault(RuntimeError):
    pass


class ActuatorSink:
    """Single-threaded consumer of MotionOutput. Starts disabled; faults latch.

    arm(authorized=True) is independent of the motion controller's start command.
    recover() confirms disable and clears the fault, but does not arm.
    The caller must enforce cadence and monitor process/I/O liveness externally.
    """
    def __init__(self, profile, backend: Backend, *, joints=JOINTS):
        self.calibration = validate_profile(profile, joints)  # before any backend call
        self.backend = backend
        self.armed = False
        self.fault = ''
        self.last_timestamp = None
        self._disable()

    def _disable(self):
        self.armed = False
        try:
            self.backend.disable_all()
        except Exception as exc:
            self.fault = 'disable not confirmed: ' + str(exc)
            raise ActuatorFault(self.fault) from exc

    def _fail(self, reason):
        self.fault = reason
        self._disable()
        raise ActuatorFault(reason)

    def arm(self, *, authorized=False):
        if authorized is not True:
            raise ActuatorFault('explicit authorization required')
        if self.fault:
            raise ActuatorFault('recover required: ' + self.fault)
        self.armed = True

    def disarm(self):
        self._disable()

    def recover(self):
        self._disable()
        self.fault = ''
        # Keep last_timestamp: recovery must not allow replay of the failed frame.

    def apply(self, output):
        if self.fault:
            raise ActuatorFault('recover required: ' + self.fault)
        if not self.armed:
            return False
        try:
            if output.valid is not True:
                raise ValueError('invalid motion output')
            if not number(output.timestamp) or output.timestamp < 0 or (
                    self.last_timestamp is not None and output.timestamp <= self.last_timestamp):
                raise ValueError('non-increasing output timestamp')
            self.last_timestamp = output.timestamp
            if output.armed is not True or output.powered is not True:
                raise ValueError('motion permission or power lost')
            if not isinstance(output.angles, (tuple, list)) or len(output.angles) != 18:
                raise ValueError('expected 18 angles')
            frame = []
            for cal in self.calibration:
                q = output.angles[JOINTS.index(cal.joint)]
                a, b, c = cal.angles_rad
                if not number(q) or not a <= q <= c:
                    raise ValueError(f'{cal.joint}: outside calibrated range')
                lo, hi = (0, 1) if q <= b else (1, 2)
                fraction = (q - cal.angles_rad[lo]) / (cal.angles_rad[hi] - cal.angles_rad[lo])
                pulse = cal.pulses_us[lo] + fraction * (cal.pulses_us[hi] - cal.pulses_us[lo])
                if not number(pulse) or not min(cal.pulses_us) <= pulse <= max(cal.pulses_us):
                    raise ValueError('invalid interpolated pulse')
                frame.append(PulseTarget(cal.joint, cal.board, cal.channel, pulse))
            # Validate the WHOLE frame before any write. Backend errors may still
            # leave physical partial writes; disable is best effort, not a guarantee.
            self.backend.write_frame(tuple(frame))
        except Exception as exc:
            self._fail(str(exc))
        return True


class FakeBackend:
    """Memory-only backend for contract checks. Never opens a device."""
    def __init__(self):
        self.frames = []
        self.disabled = True

    def disable_all(self):
        self.disabled = True

    def write_frame(self, frame):
        self.frames.append(frame)
        self.disabled = False
