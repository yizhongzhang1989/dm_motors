"""Import an observer in a fresh process and verify its actual heartbeat module.

No ROS initialization, node creation, broker connection, or motor command.
Run with the exact prospective observer environment before freezing admission.
"""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
import runpy


def reference(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('observer', type=Path)
    parser.add_argument('heartbeat', type=Path)
    args = parser.parse_args()
    namespace = runpy.run_path(str(args.observer), run_name='dependency_preflight')
    actual = reference(inspect.getfile(namespace['PumpHeartbeat']))
    expected = reference(args.heartbeat)
    passed = actual == expected
    print(json.dumps(dict(passed=passed, observer=reference(args.observer),
                          actual_heartbeat=actual, expected_heartbeat=expected,
                          hardware_admission=False), indent=2))
    return 0 if passed else 2


if __name__ == '__main__':
    raise SystemExit(main())
