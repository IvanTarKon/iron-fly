"""Run the angle generator without PyBullet, HTTP, neural network or motors."""
import argparse
import json
import math
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from motion import MotionController, PERIOD
from brain_control import BrainControl
from joint_names import JOINTS


def output_frame(output):
    """Export targets as data; invalid angles are withheld, never a command."""
    valid = (output.valid is True and len(output.angles) == len(JOINTS)
             and all(type(q) in (int, float) and math.isfinite(q) for q in output.angles))
    return dict(timestamp=output.timestamp, time_unit="s", angle_unit="rad",
                state=output.state, valid=valid, armed=output.armed, powered=output.powered,
                command_ready=valid and output.armed and output.powered,
                angles_rad=dict(zip(JOINTS, output.angles)) if valid else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=10)
    parser.add_argument('--jsonl', action='store_true',
                        help='one JSON frame per step on stdout; no text footer')
    args = parser.parse_args()
    if not 1 <= args.seconds <= 3600:
        parser.error('--seconds must be 1..3600')
    controller = MotionController()
    brain = BrainControl(controller)
    brain.accept('forward', controller)
    deadline = time.monotonic()
    try:
        # Stop two seconds before ending; short runs only raise/hold the stance.
        for tick in range(args.seconds * 50):
            if tick >= max(0, args.seconds - 2) * 50:
                brain.accept('stop', controller)
            output = controller.update_motion(brain.next_command(controller), PERIOD)
            brain.observe(output)
            if args.jsonl:
                print(json.dumps(output_frame(output), allow_nan=False), flush=True)
            elif tick % 50 == 0:
                print(json.dumps({'time':round(output.timestamp,2), 'state':output.state,
                                  'armed':output.armed, 'valid':output.valid,
                                  'angles_rad':output.angles}), flush=True)
            deadline += PERIOD
            time.sleep(max(0, deadline-time.monotonic()))
    except KeyboardInterrupt:
        pass  # No actuator or external process is connected by this example.
    if not args.jsonl:
        print('Finished. No PyBullet or physical motor output.', flush=True)


if __name__ == '__main__':
    main()
