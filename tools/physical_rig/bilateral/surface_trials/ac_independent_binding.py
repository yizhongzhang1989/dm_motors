"""Bind every execution-config value, including artifacts and output identity."""
import hashlib
import json
import math


def contract_digest(config):
    body={k:v for k,v in config.items()if k not in ('contract','execution_review')}
    return hashlib.sha256(json.dumps(body,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def validate_contract(config, review=None, now=None):
    if config.get('protocol')!='ac_independent_damping_v1' or type(config.get('hardware_admission'))is not bool:
        raise ValueError('Explicit AC protocol/admission required')
    if config.get('contract')!=contract_digest(config):
        raise ValueError('Complete configuration digest differs')
    if config['hardware_admission']:
        if (not isinstance(review,dict) or review.get('hardware_admission')is not True
                or review.get('session')!=config.get('session')
                or review.get('config_sha256')!=config['contract']
                or type(review.get('checked_at'))not in (int,float)
                or now is None or not math.isfinite(now) or not 0<=now-review['checked_at']<5.
                or review.get('full_private_pass')is not True
                or review.get('fresh_core_and_native_binding')is not True):
            raise ValueError('Fresh complete execution review required')
