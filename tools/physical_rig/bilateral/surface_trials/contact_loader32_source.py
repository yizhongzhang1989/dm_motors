"""Select a softer C loading fixture in copied model inputs only.

A/B controller gains and all physical, native, motion and stop limits stay
unchanged. Native C P code changes from 82 to 32; D code remains 32. The
existing non-contact legacy branch retains its original C gains.
"""
from pathlib import Path
import re
from source_priority import replace_once

KP_CODE = 32
KP_REQUEST = (KP_CODE + .5)*500/4095


def model(source):
    rig = Path(source) / 'probe/three_motor_rig'
    path = rig / 'contact26_wave.hpp'
    text = replace_once(path.read_text(), 'constexpr double ff_absolute_limit=.75;',
        'constexpr double ff_absolute_limit=.75;\nconstexpr double kp_request=(32.+.5)*500./4095.;')
    text = replace_once(text, 't.kp=t7_cp82d32_26::kp_request;', 't.kp=kp_request;')
    text, count = re.subn(r'(wanted\{\{[0-9]+,2047,)82(,32,unsigned)', r'\g<1>32\2', text)
    assert count == 1
    path.chmod(0o644)
    path.write_text(text)
    path = rig / 'ordinary_k20_cp82d32_26_profile.hpp'
    text = replace_once(path.read_text(),
        'c["c_kp"].as<double>()==t7_cp82d32_26::kp_request',
        'c["c_kp"].as<double>()==(s.contact_input ? ordinary_k20_contact26_wave::kp_request : t7_cp82d32_26::kp_request)')
    path.chmod(0o644)
    path.write_text(text)
