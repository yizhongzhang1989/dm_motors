"""Read-only precheck for the existing near-negative main entry; no motion."""
import math,time
from pathlib import Path
from workflow_common import read,ref,checked,module
LOWER=-334.6834718193886
def validate(fresh):
    for port in ['8081','8082','8088']:
        a=fresh['snapshot'][port]['state']
        if not (a['phase']==a['status']==0 and a['ready']and a['feedback_fresh']and not a['target_active']and not a['active_source']):
            raise ValueError('Original source-free disabled entry required')
        if not all(math.isfinite(a[k])for k in ['position','native_position','velocity','torque']):raise ValueError('Finite current entry required')
    b=fresh['snapshot']['8082']['state'];gap=b['position']-LOWER
    if not .019<=gap<=.026:raise ValueError('Original19..26mrad negative main-entry clearance required')
    return dict(passed=True,lower_clearance=gap,position=b['position'],native_position=b['native_position'],physical_calls=0,read_only=True,full_main_paired32_admission_still_required=True)
def inspect(sequence,state):
    if any(state[k]!=sequence['initial_'+k.removeprefix('current_')]for k in ['current_binding','current_wrapper','current_environment','current_preparation']):
        raise ValueError('Main-only initial core differs')
    observer=module('main_only_current_observer',checked(state['current_wrapper']))
    if observer.D!=read(state['current_binding']):raise ValueError('Main-only observer core differs')
    fresh=observer.fresh()
    if not 0<=time.monotonic()-fresh['checked_at']<60:raise ValueError('Fresh current entry required')
    return dict(passed=True,source=ref(__file__),current_binding=state['current_binding'],fresh=fresh,geometry=validate(fresh),no_positioning_call=True,hardware_admission=False)
