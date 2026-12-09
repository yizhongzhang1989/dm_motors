"""Cross-check this declared departure task; does not grant hardware admission."""


def check(selection, *, parameters, limits, waveform, geometry, phases,
          protocol, face, source_gains):
    expected = dict(parameters=parameters, limits=limits, waveform=waveform,
                    geometry_helper=waveform, geometry=geometry,
                    phases=list(phases), plateau_windows=[],
                    held_before_release_window=None,
                    motion_before_release_window=[25.5, 26.],
                    free_motion_window=[10., 25.], source_gains=source_gains,
                    hardware_admission=False)
    for key, value in expected.items():
        if selection.get(key) != value:
            raise ValueError('Departure selection differs: ' + key)
    release = selection['release']
    expected_release = dict(kind='fixed-endpoint-moving-input', endpoint=26.,
                            neutral_hold=.1, AB_active_after_input_removal=5.,
                            A_clamped=False, protocol=protocol,
                            motion_witness=False, contact_witness=False)
    if release != expected_release or selection['geometry']['release_face'] != face:
        raise ValueError('Departure release semantics differ')
    return dict(consistent=True, hardware_admission=False, physical_motion_verified=False)
