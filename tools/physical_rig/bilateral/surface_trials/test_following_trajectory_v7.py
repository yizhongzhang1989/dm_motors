import unittest

from following_trajectory_v7 import evaluate


BIN = 25 / 65535


def score(kind):
    rows = []
    for j in range(45):
        da = db = 0.002
        completed = True
        if kind == "pauses":
            da = db = 0.004 if j % 2 == 0 else 0.0
        if kind == "stationary":
            da = db = 0.0
        if kind == "stuck":
            db = 0.0
        if kind == "missing" and j == 12:
            completed = False
        if kind == "one_code" and j == 12:
            db = -BIN
        if kind == "large_reverse" and j == 12:
            db = -3 * BIN
        rows.append(dict(begin=j * 0.1, end=(j + 1) * 0.1,
                         A_delta=da, B_delta=db, completed=completed))
    return evaluate(rows, begin=0, end=4.5, direction=1,
                    free_verified=kind != "free_unverified",
                    requested_stroke_rad=0.09, requested_speed=0.02)


class TrajectoryEvidence(unittest.TestCase):
    def test_constant_ideal_follower(self):
        r = score("constant")
        self.assertTrue(r["free_leg_qualified"])
        self.assertFalse(r["full_usability_qualified"])

    def test_ideal_follower_with_pauses_and_complete_stroke(self):
        r = score("pauses")
        self.assertEqual(r["legacy"]["whole_window_following"], "failed")
        self.assertFalse(r["legacy"]["requested_speed_covered"])
        self.assertEqual(r["response_supported_bins"], 45)
        self.assertTrue(r["free_leg_qualified"])

    def test_stationary_trace_cannot_complete_movement(self):
        r = score("stationary")
        self.assertEqual(r["trajectory_response"], "passed")
        self.assertEqual(r["status"], "not_covered")
        self.assertFalse(r["free_leg_qualified"])

    def test_stuck_follower_fails(self):
        r = score("stuck")
        self.assertTrue(r["declared_motion_completed"])
        self.assertEqual(r["status"], "failed")

    def test_missing_bin_is_not_discarded(self):
        r = score("missing")
        self.assertEqual(r["total_bins"], 45)
        self.assertEqual(r["status"], "not_covered")

    def test_unknown_free_space_is_not_qualified(self):
        self.assertFalse(score("free_unverified")["free_leg_qualified"])

    def test_one_code_negative_is_retained_and_unresolved(self):
        r = score("one_code")
        self.assertEqual(r["legacy"]["whole_window_following"], "failed")
        self.assertEqual(r["legacy"]["counts"]["reverse"], 1)
        self.assertEqual(r["unresolved_negative_bins"], 1)
        self.assertEqual(r["resolved_reverse_bins"], 0)
        self.assertEqual(r["response_supported_bins"], 44)

    def test_resolved_reverse_still_fails(self):
        r = score("large_reverse")
        self.assertEqual(r["resolved_reverse_bins"], 1)
        self.assertEqual(r["status"], "failed")


if __name__ == "__main__":
    unittest.main()
