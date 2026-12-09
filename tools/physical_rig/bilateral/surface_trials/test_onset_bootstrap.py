"""Disabled discovery may wait for queued data; it cannot change active limits."""
import copy
from onset_bootstrap import initial_feedback_ready


def test_readiness():
    now=1000000000
    latest={i:dict(ns=now-2000000,at=now-1000000)for i in(1,2,3)}
    states={i:now-1000000 for i in(1,2,3)}
    assert initial_feedback_ready(latest,states,now)
    assert not initial_feedback_ready({},states,now)
    assert not initial_feedback_ready(latest,{},now)
    for axis in(1,2,3):
        queued=copy.deepcopy(latest)
        queued[axis]=dict(ns=now-9000000,at=now-100000)
        assert not initial_feedback_ready(queued,states,now)
        queued[axis]=latest[axis]
        assert initial_feedback_ready(queued,states,now)
        for sample in (dict(ns=now-20000000,at=now-13000000),
                       dict(ns=now-9000000,at=now-1000000),
                       dict(ns=now+1,at=now),dict(ns=now-1,at=now+1)):
            queued[axis]=sample
            assert not initial_feedback_ready(queued,states,now)
        stale=dict(states);stale[axis]=now-20000000
        assert not initial_feedback_ready(latest,stale,now)


if __name__ == '__main__':
    test_readiness()
    print('Disabled discovery readiness uses unchanged20ms freshness and8ms delivery limits; queued, stale, future and missing inputs rejected.')
