import unittest

from realtime_thread_budget import evaluate


class RealtimeBudget(unittest.TestCase):
    def test_existing_physical_and_private_overlap_is_rejected(self):
        result = evaluate(existing_tids=list(range(1, 14)),
                          planned_roles={"graph": 13, "supervisors": 2,
                                         "source_receivers": 2}, thread_limit=25)
        self.assertFalse(result["budget_fits"])
        self.assertEqual(result["total_with_reserve"], 32)

    def test_sequential_composition_retains_background_and_reserve(self):
        result = evaluate(existing_tids=[1, 2, 3],
                          planned_roles={"graph": 13, "supervisors": 2,
                                         "source_receivers": 2}, thread_limit=25)
        self.assertTrue(result["budget_fits"])
        self.assertEqual(result["headroom"], 3)
        self.assertFalse(result["hardware_admission"])
        self.assertFalse(result["realtime_requests_guaranteed"])

    def test_exact_limit_and_one_over(self):
        self.assertTrue(evaluate(existing_tids=[1, 2, 3],
                                 planned_roles={"graph": 20},
                                 thread_limit=25)["budget_fits"])
        self.assertFalse(evaluate(existing_tids=[1, 2, 3],
                                  planned_roles={"graph": 21},
                                  thread_limit=25)["budget_fits"])

    def test_invalid_budget_data_is_rejected(self):
        valid = dict(existing_tids=[1, 2], planned_roles={"graph": 17},
                     thread_limit=25)
        for change in (dict(existing_tids=[1, 1]), dict(existing_tids=[True]),
                       dict(planned_roles={"source": -1}),
                       dict(planned_roles={"source": 1.5}),
                       dict(planned_roles={}), dict(thread_limit=True),
                       dict(reserve=-1)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                evaluate(**dict(valid, **change))


if __name__ == "__main__":
    unittest.main()
