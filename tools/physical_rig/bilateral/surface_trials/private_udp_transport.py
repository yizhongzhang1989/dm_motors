"""Private214 loopback admission with exact deployed UDP XML bytes."""
import hashlib
import os
from pathlib import Path
PROFILE_SHA256 = 'f451161bfc64b4519d835135db9963ea35fb450eb010533458e7b0b2b9ae3520'

def require_private_loopback():
    assert os.environ.get('ROS_DOMAIN_ID') == '214', 'Private214 required'
    assert os.environ.get('RMW_IMPLEMENTATION') == 'rmw_fastrtps_cpp'
    assert 'LD_PRELOAD' not in os.environ
    if os.environ.get('ROS_LOCALHOST_ONLY') == '1':
        return  # Historical fixture transport, including RMW-added SHM.
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '0'
    assert not any(os.environ.get(k) for k in ('FASTDDS_DEFAULT_PROFILES_FILE',
        'SKIP_DEFAULT_XML', 'RMW_FASTRTPS_USE_QOS_FROM_XML'))
    path = Path(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
    assert hashlib.sha256(path.read_bytes()).hexdigest() == PROFILE_SHA256, 'Unapproved private transport XML'
