"""Reject inconsistent contact selection metadata before hardware admission.

Content hashes identify files; they do not establish agreement between the
selected waveform, release classification, and independently enforced limits.
"""


def check(selection, *, parameters, limits, protocol, waveform, phases,
          load_windows, moving):
    def require(condition, message):
        if not condition:
            raise ValueError(message)

    require(selection['parameters'] == parameters, 'Selected parameters differ')
    require(selection['limits'] == limits, 'Selected physical limits differ')
    require(selection['waveform'] == waveform, 'Selected waveform differs')
    require(selection['geometry_helper'] == waveform, 'Geometry helper differs')
    require(tuple(selection['phases']) == tuple(phases), 'Selected phases differ')
    require(selection['plateau_windows'] == load_windows, 'Load windows differ')
    release = selection['release']
    require(release['protocol'] == protocol, 'Release protocol differs')
    require(release['endpoint'] == phases[-1], 'Release endpoint differs')
    require(release['AB_active_after_input_removal'] == 5.
            and release['A_clamped'] is False, 'Normal release conditions differ')
    require(release['motion_witness'] is False
            and release['contact_witness'] is False,
            'Preparation cannot grant physical witnesses')
    kind = 'fixed-endpoint-moving-input' if moving else 'fixed-endpoint-held-input'
    face = 'positive_contact_moving' if moving else 'positive_contact_hold'
    require(release['kind'] == kind, 'Release classification differs')
    require(selection['geometry']['release_face'] == face, 'Geometry face differs')
    if moving:
        require(selection.get('held_before_release_window') is None,
                'Moving release retains stale terminal hold window')
        require(selection.get('motion_before_release_window') == [25.5, 26.],
                'Actual motion window differs')
        require(selection['geometry']['final_ramp'] == [25.5, 26.],
                'Final ramp differs')
    require(selection['hardware_admission'] is False,
            'Selection is not hardware admission')
    return {'consistent': True, 'hardware_admission': False,
            'physical_motion_verified': False}
