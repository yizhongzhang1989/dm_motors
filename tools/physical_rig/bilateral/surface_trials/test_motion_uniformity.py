import importlib.util
from pathlib import Path
import numpy as np
import pytest
spec=importlib.util.spec_from_file_location('motion_uniformity',Path(__file__).with_name('motion_uniformity.py'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

@pytest.mark.parametrize('rate',[-.02,.02])
@pytest.mark.parametrize('phase',[0.,.25,.75])
def test_constant_rate_survives_position_quantization(rate,phase):
 t=np.arange(2500)*.002;q=np.floor((rate*t+phase*m.BIN)/m.BIN)*m.BIN
 r=m.measure(q,sample_period=.002,expected_rate=rate)
 assert r['passed'] and r['uniform_fraction']==1 and r['unresolved_fraction']==0

def test_same_mean_rate_does_not_hide_long_stick_and_short_slip():
 t=np.arange(2500)*.002;q=.02*(np.floor(t)+np.minimum((t%1)/.1,1))
 rate=np.polyfit(t,q,1)[0]
 assert .8<=rate/.02<=1.2
 r=m.measure(q,sample_period=.002,expected_rate=.02)
 assert not r['passed'] and r['unresolved_fraction']>.7 and r['longest_unresolved_window_start_run_s']>.7

def test_static_quantized_jitter_is_not_motion():
 q=np.tile([0.,m.BIN],1250)
 r=m.measure(q,sample_period=.002,expected_rate=.02)
 assert not r['passed'] and r['uniform_fraction']==0 and r['unresolved_fraction']==1

def test_wrong_direction_fails_despite_correct_absolute_speed():
 r=m.measure(-.02*np.arange(2500)*.002,sample_period=.002,expected_rate=.02)
 assert not r['passed'] and r['reverse_fraction']==1

@pytest.mark.parametrize('position,period,rate',[(np.zeros(20),.002,.02),(np.full(200,np.nan),.002,.02),(np.zeros(200),0,.02),(np.zeros(200),.003,.02),(np.zeros(200),.002,0),(np.zeros(200),.002,.001)])
def test_invalid_or_unresolved_inputs_refused(position,period,rate):
 with pytest.raises(ValueError):m.measure(position,sample_period=period,expected_rate=rate)
