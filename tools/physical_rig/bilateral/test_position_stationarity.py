import pytest
from position_stationarity import position_stationarity


def history(speed=0.):
    return {a: [(1.+i*.002, 20.*a+speed*i*.002+(i%2)*25/65535)
                for i in range(60)] for a in (1, 2)}


def test_stationary_encoder_quantization_and_moving_or_stale_history():
    h=history()
    assert position_stationarity(h,1.12)['qualified']
    assert not position_stationarity(history(.02),1.12)['qualified']
    assert not position_stationarity(h,1.15)['qualified']
    assert not position_stationarity(h,1.12,after=1.08)['qualified']
    assert not position_stationarity(h,1.1)['qualified']
    h[2]=h[2][::3]
    assert not position_stationarity(h,1.12)['qualified']


@pytest.mark.parametrize('bad', ['nan','duplicate','backwards','jump'])
def test_invalid_or_discontinuous_history_cannot_qualify(bad):
    h=history();t,q=h[1][30]
    if bad=='nan':h[1][30]=(t,float('nan'))
    if bad=='duplicate':h[1][30]=h[1][29]
    if bad=='backwards':h[1][30]=(t-.1,q)
    if bad=='jump':h[1][30]=(t,q+.005)
    assert not position_stationarity(h,1.12)['qualified']
