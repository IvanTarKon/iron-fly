"""Exercise MotionController -> ActuatorSink -> memory only; never drives motors."""
import argparse
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from actuator_sink import ActuatorSink, FakeBackend, JOINTS


def synthetic_profile():
    # Broad fictitious range and endpoints for fake backend only. Not a robot file.
    return {'joints': {name: {'board': f'fake-{i // 9}', 'channel': i % 9,
                             'angles_rad': [-4., 0., 4.],
                             'pulses_us': [1000., 1500., 2000.]}
                       for i, name in enumerate(JOINTS)}}


def main():
    from motion import MotionController, get_motion_command, PERIOD
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--authorize-fake-output', action='store_true')
    args = parser.parse_args()
    controller = MotionController()
    backend = FakeBackend()
    sink = ActuatorSink(synthetic_profile(), backend)
    if args.authorize_fake_output:
        sink.arm(authorized=True)
    try:
        for i in range(450):
            output = controller.update_motion(get_motion_command(controller.time, 'start' if i == 0 else ('move' if 300 <= i < 400 else 'stop'), vx=.03 if 300 <= i < 400 else 0.), PERIOD)
            sink.apply(output)
        print(f'fake frames={len(backend.frames)} state={output.state}; no device opened')
    finally:
        sink.disarm()
    assert backend.disabled
    assert len(backend.frames) == (450 if args.authorize_fake_output else 0)


if __name__ == '__main__':
    main()
