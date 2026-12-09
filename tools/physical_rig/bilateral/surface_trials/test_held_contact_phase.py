"""Exercise the selected copied Python guards; no ROS or hardware calls."""
from pathlib import Path
import sys


def main(directory):
    sys.path.insert(0, str(Path(directory).resolve()))
    from contact_release_trigger import Observation, POSITION_BIN, MovingUnloadTrigger
    from contact_release_margin import MarginUnloadTrigger
    from contact_release_five_bins import PersistentUnloadTrigger
    from contact_release_witness_base import event_clock
    checked = 0
    for detector_type in (MovingUnloadTrigger, MarginUnloadTrigger, PersistentUnloadTrigger):
        for face in ('lower', 'upper'):
            for begin, active, expected in ((112.5, True, False),
                                             (112.8, True, True),
                                             (126., True, False),
                                             (112.8, False, False)):
                detector = detector_type(100., face)
                detector.observe(Observation(2, 1, 101., 101.0001,
                                             detector.boundary, True, True))
                first = None
                for j in range(120):
                    for axis in (1, 2, 3):
                        stamp = begin + j * .002
                        sign = detector.sign if axis != 3 else -detector.sign
                        position = (detector.boundary if axis == 2 else 0.)
                        position += sign * (3 + j / 3) * POSITION_BIN
                        event = detector.observe(Observation(axis, 100+j, stamp,
                            stamp + axis * .0001, position, True, active))
                        if event is not None and first is None:
                            first = event
                assert (first is not None) == expected, (detector_type, face, begin, active)
                if expected:
                    assert 113. <= first['host_time'] < 113.003, first
                checked += 1
    for stamp, now, expected in ((112.9999, 113., False), (113., 113.001, True),
                                  (113., 113.0041, False), (125.9, 125.9, False)):
        event = dict(host_time=stamp, relative_time=stamp-100., clearance_mrad=1., axes={})
        try:
            event_clock(event, 100., now)
            accepted = True
        except ValueError:
            accepted = False
        assert accepted == expected
        checked += 1
    print('held phase Python cases passed:', checked)


if __name__ == '__main__':
    main(sys.argv[1])
