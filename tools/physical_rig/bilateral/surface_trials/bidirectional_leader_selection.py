"""Exact current bidirectional selection, no hardware admission."""
from free_leader_bidirectional005 import MOTION_WINDOWS, PLATEAU_WINDOWS

def check(selection, *, parameters, limits, waveform, geometry, phases,
          protocol, face, source_gains):
    expected=dict(parameters=parameters,limits=limits,waveform=waveform,
                  geometry_helper=waveform,geometry=geometry,phases=list(phases),
                  plateau_windows=[list(v)for v in PLATEAU_WINDOWS],
                  held_before_release_window=None,motion_before_release_window=[25.5,26.],
                  free_motion_windows=[list(v[:2])for v in MOTION_WINDOWS],
                  source_gains=source_gains,hardware_admission=False)
    for key,value in expected.items():
        if selection.get(key)!=value:raise ValueError('Bidirectional selection differs: '+key)
    release=dict(kind='fixed-endpoint-moving-input',endpoint=26.,neutral_hold=.1,
                 AB_active_after_input_removal=5.,A_clamped=False,protocol=protocol,
                 motion_witness=False,contact_witness=False)
    if selection['release']!=release or geometry['release_face']!=face:
        raise ValueError('Bidirectional release semantics differ')
    return dict(consistent=True,hardware_admission=False,physical_motion_verified=False)
