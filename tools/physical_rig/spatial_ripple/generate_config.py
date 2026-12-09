#!/usr/bin/env python3
"""Reproduce the fixed, offline-only spatial-ripple assets. Never fits new data."""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
G = Path('/home/robot/.ros/dm_motor_optimization/20261110-k20-k1000')
TRAINED = G / 'control-design/sliding-frf-map/TRAINED.json'
MODEL = G / 'vibration-protocol/SLIDING-FRF-V3-CALIBRATION.json'
TRAINED_SHA = '7dc85a8b62b81444e315d67ab69f37f6e52c9a4dc0cdcd80285b6b6a0f405cb5'
MODEL_SHA = 'e321a5384eb3765d6ba9fc9b6facbcde182352c0215c6a02ffca7ddbcbaae0a0'
COMPONENTS = [
    dict(order=720, beta_real=.00017585805072899488, beta_imag=-.00026408429291870095,
         h_real=-.003711941775949408, h_imag=-.007542326230616087),
    dict(order=840, beta_real=-.0002637285068230067, beta_imag=-.000060009261928468255,
         h_real=-.010129606272420493, h_imag=-.0048384724457705905),
    dict(order=960, beta_real=.000030796423540938034, beta_imag=.00027138722380521015,
         h_real=-.008693922777134943, h_imag=.0009530646951103149),
]
SCALARS = dict(alpha=.25, design_velocity=-.29, lead_seconds=.0023,
               phase_anchor=-311.1932146965627, quantum=20/4095, cap_codes=6,
               feedback_age_limit=.010, step_gap_limit=.006,
               taper_start=.8, full_start=2.05, full_end=8.05, taper_end=9.3,
               neutral_start=10.05, duration=15.1)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def load_pinned(path, expected):
    raw = path.read_bytes()
    if sha(raw) != expected:
        raise ValueError(f'Frozen source changed: {path}')
    return json.loads(raw)


def base_csv():
    out = io.StringIO(newline='')
    writer = csv.writer(out, lineterminator='\n')
    writer.writerow(['time', 'axis', 'position', 'velocity', 'kp', 'kd', 'torque'])
    for tick in range(7551):
        t = tick / 500
        if tick >= 5025:
            v, d, ff = 0., 0., 0.
        else:
            ramp = 0. if tick <= 150 else 1. if tick >= 275 else .5*(1-math.cos(math.pi*(tick-150)/125))
            v, d, ff = -.3*ramp, 1.305, -.0947990125*ramp
        writer.writerow([f'{t:.3f}', 2, '0', format(v, '.17g'), '0', format(d, '.17g'), format(ff, '.17g')])
    return out.getvalue().encode()


def assets():
    trained = load_pinned(TRAINED, TRAINED_SHA)
    model = load_pinned(MODEL, MODEL_SHA)
    assert trained['phase_anchor_rad'] == SCALARS['phase_anchor']
    points = model['calibration_points']
    evidence = []
    for c, old in zip(COMPONENTS, trained['coefficients']):
        assert c['order'] == old['order']
        assert c['beta_real'] == old['complex_real'] and c['beta_imag'] == old['complex_imag']
        f = c['order'] * .29 / (2*math.pi)
        left, right = next((a,b) for a,b in zip(points,points[1:]) if a['frequency_hz'] <= f <= b['frequency_hz'])
        assert right['frequency_hz'] - left['frequency_hz'] <= 7
        weight = (f-left['frequency_hz'])/(right['frequency_hz']-left['frequency_hz'])
        H0 = complex(left['Hq']['real'], left['Hq']['imag'])
        H1 = complex(right['Hq']['real'], right['Hq']['imag'])
        interpolated = H0 + weight*(H1-H0)
        H = complex(c['h_real'], c['h_imag'])
        assert abs(interpolated-H) <= 2e-17  # Arithmetic-order rounding only, never a fit.
        C = -.25*complex(c['beta_real'], c['beta_imag'])/H.conjugate()
        evidence.append(dict(order=c['order'], frequency_hz=f,
                             bracket_hz=[left['frequency_hz'],right['frequency_hz']],
                             interpolation_roundoff=abs(interpolated-H),
                             unadvanced_correction_real=C.real,
                             unadvanced_correction_imag=C.imag,
                             unadvanced_correction_amplitude=abs(C)))
    plan = base_csv()
    config = dict(schema='spatial_ripple_frozen_v1', **SCALARS, components=COMPONENTS,
                  base_plan=dict(path='base_plan.csv', sha256=sha(plan), rows=7551, axis=2, duration=15.1),
                  provenance=dict(trained_path=str(TRAINED), trained_sha256=TRAINED_SHA,
                                  model_path=str(MODEL), model_sha256=MODEL_SHA,
                                  original_policy_sha256=trained['policy_sha256']),
                  interpolation=evidence,
                  phase_rule='q_held_from_actual_producer_callback + design_velocity*lead_seconds; no age addition',
                  inversion_rule='C=-alpha*B/conjugate(H_positive); q decreases',
                  rounding='nearest integer, half away from zero, AFTER summing and windowing all three components',
                  shadow_rule='compute the same alpha=.25 candidate; applied delta code is exactly zero',
                  fault_rule='latched terminal source-scoped NEUTRAL and supervisor STOP; no automatic recovery',
                  limitations=['Engineering objective is measured compact M; physical Q can worsen.',
                               'Original four-case package remains unqualified; later evidence is cross-protocol.',
                               'Observed gain/phase scatter is descriptive and is not a future bound.',
                               'No hardware execution or deployment is authorized by this asset.'])
    config_raw = (json.dumps(config, indent=2, allow_nan=False)+'\n').encode()
    lines = ['#pragma once', '#include "core.hpp"', 'namespace spatial_ripple {',
             f'inline constexpr char frozen_config_sha256[] = "{sha(config_raw)}";',
             f'inline constexpr char base_plan_sha256[] = "{sha(plan)}";',
             'inline bool frozen_config_matches(const Config &c) {', '  return']
    checks = [f'c.{key} == {repr(value)}' for key,value in SCALARS.items()]
    for i, component in enumerate(COMPONENTS):
        checks.extend(f'c.components[{i}].{key} == {repr(value)}' for key,value in component.items())
    lines += ['    '+check+(' &&' if i<len(checks)-1 else ';') for i,check in enumerate(checks)]
    lines += ['}', '} // namespace spatial_ripple', '']
    return {'base_plan.csv':plan, 'frozen_config.json':config_raw,
            'generated_config.hpp':'\n'.join(lines).encode()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Verify exact existing bytes; write nothing.')
    args = parser.parse_args()
    for name, raw in assets().items():
        path = HERE/name
        if args.check or path.exists():
            if not path.exists() or path.read_bytes() != raw:
                raise ValueError(f'Refusing to overwrite differing frozen asset: {path}')
        else:
            path.write_bytes(raw)
        print(f'{sha(raw)}  {path}')


if __name__ == '__main__':
    main()
