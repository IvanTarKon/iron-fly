"""Read three registers at exactly two explicit addresses. Never initialize PWM."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from pca9685_backend import Pca9685Backend, open_bus


def main(argv=None, bus_factory=open_bus):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bus', type=int, required=True)
    parser.add_argument('--address-a', type=lambda v: int(v, 0), required=True)
    parser.add_argument('--address-b', type=lambda v: int(v, 0), required=True)
    parser.add_argument('--frequency', type=float, required=True, help='planned Hz; probe does not set it')
    args = parser.parse_args(argv)
    backend = Pca9685Backend(bus_number=args.bus, addresses={'A':args.address_a, 'B':args.address_b},
                             frequency_hz=args.frequency, bus_factory=bus_factory)
    try:
        print(json.dumps(backend.probe()))
    finally:
        backend.close()  # probe-only close does not write


if __name__ == '__main__': main()
