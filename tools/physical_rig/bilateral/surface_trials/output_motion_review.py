"""Saved-only independent position-window check; no ROS or control interface."""
import math

POSITION_STEP = 25 / 65535


class OutputMotionReview:
    def __init__(self, start, direction):
        assert math.isfinite(start) and direction in (-1, 1)
        self.start, self.direction = start, direction
        self.samples, self.qualifying = [], []
        self.origin = None
        self.last = None
        self.evidence = dict(window=False, sustained=False, opposite=False)

    def observe(self, receive, sequence, position):
        assert math.isfinite(receive) and math.isfinite(position)
        assert receive >= self.start and type(sequence) is int and sequence > 0
        value = (receive, sequence, position)
        if self.last is not None:
            if sequence == self.last[1]:
                assert value == self.last
                return self.evidence
            assert sequence > self.last[1] and receive > self.last[0]
            if receive-self.last[0] >= .020:
                self.samples, self.qualifying = [], []
        else:
            self.origin = position
        self.last = value
        self.samples.append(value)
        # Retain the newest preceding sample outside the window as well.
        while len(self.samples) > 1 and self.samples[1][0] < receive-.140:
            self.samples.pop(0)
        result = dict(window=False, sustained=False, opposite=False)
        if receive >= self.start+.200:
            result['opposite'] = self.direction*(position-self.origin) <= -4*POSITION_STEP
            anchors = []
            for duration, maximum, displacement in ((.100, .120, 4*POSITION_STEP), (.020, .040, POSITION_STEP)):
                eligible = [v for v in self.samples if v[0] <= receive-duration+1e-12]
                if not eligible:
                    break
                anchor = eligible[-1]
                elapsed = receive-anchor[0]
                progress = self.direction*(position-anchor[2])
                anchors.append(dict(receive=anchor[0], elapsed=elapsed, progress=progress,
                                    rate=progress/elapsed,
                                    passed=elapsed < maximum and progress >= displacement-1e-12 and progress/elapsed >= .020-1e-12))
            result['anchors'] = anchors
            result['window'] = len(anchors) == 2 and all(v['passed'] for v in anchors)
            if result['window']:
                self.qualifying.append(receive)
                result['sustained'] = len(self.qualifying) >= 3 and receive-self.qualifying[0] >= .020-1e-12
            else:
                self.qualifying = []
        self.evidence = result
        return result
