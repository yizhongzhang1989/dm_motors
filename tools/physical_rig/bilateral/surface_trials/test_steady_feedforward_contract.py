import pytest
import steady_feedforward_v2 as wave
from steady_feedforward_contract import loading_target_allowed, loading_wire_allowed


def target(i=500, peak=61):
    return dict(mode=1, position=(wave.code(47000, i)+.5)*25/65535-12.5,
                velocity=0., kp=82.5*500/4095, kd=164.5*5/4095,
                torque=wave.torque_request(i, peak))


@pytest.mark.parametrize('peak', [0, 31, 61])
def test_every_selected_knot_in_request_and_wire_envelope(peak):
    for i in range(13001):
        assert loading_target_allowed(target(i, peak), 47000, 82, 164, peak)
        assert loading_wire_allowed((wave.code(47000, i), 2047, 82, 164,
                                     wave.torque_code(i, peak)), 47000, 82, 164, peak)


@pytest.mark.parametrize('key,value', [('mode', 2), ('velocity', .01), ('kp', 10.),
    ('kd', .2), ('torque', .31), ('torque', -.31), ('torque', .001),
    ('position', (46999.5)*25/65535-12.5), ('position', (47420.5)*25/65535-12.5),
    ('position', float('nan')), ('torque', float('inf')), ('torque', True)])
def test_unselected_target_is_rejected(key, value):
    bad = target(); bad[key] = value
    assert not loading_target_allowed(bad, 47000, 82, 164, 61)


@pytest.mark.parametrize('index,value', [(0,46999), (0,47420), (1,2046),
    (2,81), (3,163), (4,1985), (4,2109), (4,2047.0)])
def test_unselected_raw_tuple_is_rejected(index, value):
    codes = [47000, 2047, 82, 164, 2047]; codes[index] = value
    assert not loading_wire_allowed(codes, 47000, 82, 164, 61)


def test_zero_stage_and_unselected_configuration_cannot_masquerade_as_input():
    assert not loading_wire_allowed((32767, 2047, 0, 0, 2047), 47000, 82, 164, 61)
    assert not loading_target_allowed({}, 47000, 82, 164, 61)
    assert not loading_target_allowed(target(), 47000, 82, 164, 62)
    assert not loading_wire_allowed((65535, 2047, 82, 164, 2047), 65535, 82, 164, 61)
