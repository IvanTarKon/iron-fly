"""Finite algorithm-driven servo bench. Fake by default; real single unloaded servo only."""
import argparse
import json
from pathlib import Path
import sys
import time
sys.path[:0] = [str(Path(__file__).resolve().parents[1] / p) for p in ('src', 'examples')]
from joint_names import JOINTS, LEGS
from actuator_sink import ActuatorSink, FakeBackend, ActuatorFault, number, validate_profile
from actuator_fake import synthetic_profile
from pca9685_backend import Pca9685Backend

MAX_GAP = .1  # stop issuance on >100 ms scheduling/generation delay; not a hardware watchdog


def ready(output, started, previous):
    if not number(output.timestamp) or output.timestamp <= previous or not output.valid:
        raise ActuatorFault('invalid/stale output')
    if output.state in ('FAULT', 'SHUTDOWN') or (output.pose_rejected and output.state in ('IDLE', 'WALK')):
        raise ActuatorFault('controller fault/rejected pose')
    if not (output.armed and output.powered):
        if started or output.state not in ('OFF', 'SETUP'):
            raise ActuatorFault('controller permission lost')
        return False  # expected initial startup, never silently re-arm after issuance
    return True


def check_period(now, previous):
    if now - previous > MAX_GAP:
        raise ActuatorFault('control period exceeded; issuance stopped')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument('--joint', choices=(*JOINTS, 'all'))
    selection.add_argument('--leg', choices=LEGS)
    parser.add_argument('--seconds', type=float, default=3., help='finite 0.1..10 seconds')
    parser.add_argument('--real-bench', action='store_true')
    parser.add_argument('--profile', type=Path, help='separate JSON hardware bench profile')
    parser.add_argument('--confirm-unloaded-disconnected-and-independent-power-cut', action='store_true')
    args = parser.parse_args(argv)
    if not number(args.seconds) or not .1 <= args.seconds <= 10:
        parser.error('--seconds must be finite 0.1..10')
    joints = (tuple(j for j in JOINTS if j.startswith(args.leg + '.')) if args.leg
              else (JOINTS if args.joint == 'all' else (args.joint,)))
    if args.real_bench:
        if len(joints) != 1:
            parser.error('multiple real servos (leg/all) prohibited with demo geometry')
        if not args.profile or not args.confirm_unloaded_disconnected_and_independent_power_cut:
            parser.error('real bench requires separate profile and explicit unloaded/disconnected/power-cut confirmation')
        raw = json.loads(args.profile.read_text())
        if not isinstance(raw, dict) or set(raw) != {'bus_number', 'addresses', 'frequency_hz', 'joints'}:
            parser.error('profile requires bus_number/addresses/frequency_hz/joints only')
        profile = {'joints': raw['joints']}
        calibration = validate_profile(profile, joints)  # before any I2C
        backend = Pca9685Backend(bus_number=raw['bus_number'], addresses=raw['addresses'],
                                 frequency_hz=raw['frequency_hz'], joints=joints)
        if any(c.board not in backend.addresses for c in calibration):
            parser.error('calibration board name missing from addresses')
    else:
        if args.profile:
            parser.error('--profile is for --real-bench only; fake uses explicit synthetic data')
        profile = {'joints': {j: synthetic_profile()['joints'][j] for j in joints}}
        backend = FakeBackend()
    # No automatic recovery in this entry point. Any error exits through finally.
    sink = None
    emitted = skipped = 0
    endpoints = set()
    started = False
    try:
        from motion import MotionController, get_motion_command, PERIOD
        controller = MotionController()  # pinned DEMO geometry, not an assembled robot
        if args.real_bench:
            backend.initialize(authorized=True)
        sink = ActuatorSink(profile, backend, joints=joints)
        if args.real_bench:
            backend.arm(authorized=True)
        sink.arm(authorized=True)  # explicit CLI joint selection; fake or confirmed real bench
        begin = previous_wall = time.monotonic()
        previous_output = -1.
        for tick in range(max(1, int(args.seconds / PERIOD))):
            now = time.monotonic()
            check_period(now, previous_wall)
            if now - begin >= args.seconds:
                break
            previous_wall = now
            command = get_motion_command(controller.time, 'start' if tick == 0 else 'move', vx=.03)
            output = controller.update_motion(command, PERIOD)
            check_period(time.monotonic(), now)
            permitted = ready(output, started, previous_output)
            previous_output = output.timestamp
            if permitted:
                sink.apply(output)
                started = True
                emitted += 1
                endpoints.update((c.joint, c.board, c.channel) for c in sink.calibration)
            else:
                skipped += 1
            delay = begin + (tick + 1) * PERIOD - time.monotonic()
            if delay > 0:
                time.sleep(delay)
    finally:
        try:
            if sink is not None:
                sink.disarm()  # full-off attempts are allowed for all outputs, never target PWM
        finally:
            if args.real_bench:
                backend.close()
    print(json.dumps(dict(mode='real-disconnected-bench' if args.real_bench else 'fake',
                          frames=emitted, skipped_startup=skipped, joints=list(joints),
                          target_endpoints=sorted(endpoints), stopped=True)))
    if not args.real_bench:
        actual = {(t.joint, t.board, t.channel) for frame in backend.frames for t in frame}
        assert actual == endpoints and all(t.joint in joints for f in backend.frames for t in f)
        assert backend.disabled
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (Exception, KeyboardInterrupt) as exc:
        print(f'Bench stopped: {exc}; no automatic recovery. Physical disable may be unconfirmed.', file=sys.stderr)
        raise SystemExit(1)
