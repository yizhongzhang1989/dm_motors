import math
import unittest
import position_ramp_phase as p
import b_short_position_ramp_probe as profile


def decode(row):
    code = [int((row['position']+12.5)*65535/25), 2047,
            int(row['kp']*4095/500), int(row['kd']*4095/5),
            int((row['torque']+10)*4095/20)]
    return [code[0]*25/65535-12.5, code[1]*100/4095-50,
            code[2]*500/4095, code[3]*5/4095, code[4]*20/4095-10]


class PhaseTest(unittest.TestCase):
    def test_all_held_ticks_in_delivery_envelope(self):
        for anchor in (8067, 8068, 32766, 32767, 32768):
            rows=profile.plan_rows(anchor)
            for tick in range(800):
                t=tick/500
                row=next(row for row in reversed(rows) if row['time']<=t)
                command=decode(row)
                for delay in (-.001, 0., .001, .019):
                    tx=t+delay
                    if 0<=tx<1.6:
                        self.assertTrue(p.phase_supported(command,tx,anchor),(tick,delay))

    def test_wrong_phase_step_and_stale_ramp_rejected(self):
        rows=profile.plan_rows(8068)
        final=decode(rows[-2]);initial=decode(rows[1])
        self.assertFalse(p.phase_supported(final,.301,8068))
        self.assertFalse(p.phase_supported(initial,.6,8068))
        middle=decode(next(row for row in rows if row['time']==.5))
        self.assertFalse(p.phase_supported(middle,.56,8068))
        self.assertFalse(p.phase_supported(middle,.46,8068))

    def test_input_fields_and_anchor_mutations(self):
        command=decode(profile.plan_rows(8068)[-2])
        self.assertTrue(p.phase_supported(command,.9,8068))
        for i in range(5):
            changed=list(command);changed[i]+=.01
            self.assertFalse(p.phase_supported(changed,.9,8068))
        for anchor in (True, 8068., 0, 65535, 8000):
            self.assertFalse(p.phase_supported(command,.9,anchor))
        for t in (math.nan, math.inf, -.1, 1.6, 2.):
            self.assertFalse(p.phase_supported(command,t,8068))


if __name__ == '__main__':
    unittest.main()
