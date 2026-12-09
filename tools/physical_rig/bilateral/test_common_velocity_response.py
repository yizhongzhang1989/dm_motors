"""Read-only common-velocity shape expectations; never import or initialize ROS."""
import ast
import json
from pathlib import Path
import subprocess
import sys

import pytest

from run_trial import FIELDS, verify_common_velocity_response

HERE = Path(__file__).resolve().parent
RATIO = .8 / 1.3
RATIO_KEY = 'common_velocity_high_frequency_ratio'
TIME_KEY = 'common_velocity_transition_time'


def config(ratio=RATIO, tau=.08):
    return {RATIO_KEY: ratio, TIME_KEY: tau}


def test_legacy_and_disabled_default_remain_compatible():
    for legacy in ({}, config(None, None)):
        value = verify_common_velocity_response(legacy)
        assert value == dict(parameters_available=False, enabled=False,
                             legacy_unshaped=True, high_frequency_ratio=None,
                             transition_time=None)
        assert not verify_common_velocity_response(legacy, 1., .08)['enabled']
    assert not verify_common_velocity_response(config(1., .08))['enabled']
    assert RATIO_KEY in FIELDS and TIME_KEY in FIELDS


def test_enabled_shape_requires_both_exact_readbacks_and_explicit_expectation():
    assert verify_common_velocity_response(config(), RATIO, .08) == dict(
        parameters_available=True, enabled=True, legacy_unshaped=False,
        high_frequency_ratio=RATIO, transition_time=.08)
    with pytest.raises(RuntimeError, match='explicit acquisition'):
        verify_common_velocity_response(config())
    for actual in ({}, config(None, None), config(1., .08), config(RATIO, .04),
                   config(RATIO + 1e-10, .08), config(None, .08), config(RATIO, None),
                   config(float('nan'), .08), config(RATIO, float('inf')),
                   config(True, .08)):
        with pytest.raises(RuntimeError):
            verify_common_velocity_response(actual, RATIO, .08)


@pytest.mark.parametrize('ratio,tau', [
    (RATIO, None), (None, .08), (0., .08), (-1., .08), (1.01, .08),
    (float('nan'), .08), (RATIO, 0.), (RATIO, -1.), (RATIO, float('inf')),
])
def test_invalid_expectations_rejected(ratio, tau):
    with pytest.raises(ValueError):
        verify_common_velocity_response(config(), ratio, tau)


def plan(tmp_path, *extra):
    return subprocess.run([
        sys.executable, '-S', str(HERE / 'run_trial.py'),
        '--stream-binary', str(tmp_path / 'not built'),
        '--output', str(tmp_path / 'new output'),
        '--condition', 'bilateral_no_friction', '--speed', '.3', *extra,
    ], capture_output=True, text=True, timeout=5)


def test_legacy_cli_defaults_and_explicit_shape_are_pure_plans(tmp_path):
    old = plan(tmp_path)
    new = plan(tmp_path, '--common-velocity-high-frequency-ratio', repr(RATIO),
               '--common-velocity-transition-time', '.08')
    assert old.returncode == new.returncode == 0, (old.stderr, new.stderr)
    a, b = json.loads(old.stdout), json.loads(new.stdout)
    assert a['plan'][RATIO_KEY] is None and a['plan'][TIME_KEY] is None
    assert b['plan'][RATIO_KEY] == RATIO and b['plan'][TIME_KEY] == .08
    assert a['geometry'] == b['geometry']
    assert a['controller_settings'] == b['controller_settings']
    assert RATIO_KEY not in b['controller_settings']  # Readback, never a write.
    assert not (tmp_path / 'new output').exists()


@pytest.mark.parametrize('extra', [
    ['--common-velocity-high-frequency-ratio', '.6'],
    ['--common-velocity-transition-time', '.08'],
    ['--common-velocity-high-frequency-ratio', 'nan', '--common-velocity-transition-time', '.08'],
    ['--common-velocity-high-frequency-ratio', '0', '--common-velocity-transition-time', '.08'],
    ['--common-velocity-high-frequency-ratio', '.6', '--common-velocity-transition-time', '0'],
    ['--common-velocity-high-frequency-ratio', '.6', '--common-velocity-transition-time', '.08', '--condition', 'unilateral_friction'],
    ['--common-velocity-high-frequency-ratio', '.6', '--common-velocity-transition-time', '.08', '--condition', 'passive'],
])
def test_invalid_cli_rejected_before_ros(tmp_path, extra):
    result = plan(tmp_path, *extra)
    assert result.returncode == 2
    assert 'rclpy' not in result.stderr
    assert not (tmp_path / 'new output').exists()


def test_actual_readback_checks_precede_both_enable_paths():
    tree = ast.parse((HERE / 'run_trial.py').read_text())
    checks, starts, enables = [], [], []
    for call in (n for n in ast.walk(tree) if isinstance(n, ast.Call)):
        if isinstance(call.func, ast.Name) and call.func.id == 'verify_common_velocity_response':
            if call.args and isinstance(call.args[0], ast.Name) and call.args[0].id in ('config', 'effective'):
                checks.append(call.lineno)
        if isinstance(call.func, ast.Name) and call.func.id == 'prepare_start':
            starts.append(call.lineno)
        if any(isinstance(n, ast.Attribute) and n.attr == 'ENABLE' for n in ast.walk(call)):
            enables.append(call.lineno)
    assert len(checks) == 2 and starts and enables
    assert max(checks) < min(starts + enables)
