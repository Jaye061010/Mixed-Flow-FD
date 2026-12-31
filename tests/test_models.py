"""Small regression checks for the analytical model and the Table 3 comparison."""

import unittest

import numpy as np
import pandas as pd

from mixedflow import compare, theory


class DiagramTests(unittest.TestCase):
    def test_platoon_leaders_at_full_penetration(self):
        # Each full platoon has one leader and four followers.
        spacing = compare.spacing("Jiang23", v=20.0, k=35.0, p=1.0, tc=0.6, tl=1.0)
        self.assertAlmostEqual(spacing, (27 + 4 * 19) / 5)

    def test_mixed_diagrams_match_the_three_nominal_cases(self):
        # At the nominal time gaps the vectorized equations recover Table 2.
        for p in (0.0, 0.6, 1.0):
            for model, case in [("Qin17", "I"), ("Yu24", "P"), ("D", "D")]:
                with self.subTest(p=p, model=model):
                    actual = compare.spacing(model, v=20.0, k=40.0, p=p)
                    self.assertAlmostEqual(actual, theory.spacing(20.0, 40.0, p, case))

    def test_no_time_gap_advantage_removes_link_effect(self):
        for k in (10.0, 90.0):
            mixed = compare.spacing("D", 15.0, k, 0.7, td=0.6, tc=0.6)
            self.assertAlmostEqual(mixed, compare.spacing("Qin17", 15.0, k, 0.7))

    def test_recovery_at_both_endpoints(self):
        # A zero loss has no recovery fraction. With all CAVs, P restores I.
        no_cavs = theory.split(0.0)
        self.assertIsNone(no_cavs["recovery"])
        self.assertIsNone(no_cavs["recovery_bound"])
        self.assertAlmostEqual(theory.split(1.0)["recovery"], 1.0)


class ComparisonTests(unittest.TestCase):
    def test_calibration_curve_tracks_direct_solution_on_a_merge(self):
        # Interleave penetration levels so a grouping error would move predictions.
        rows = pd.DataFrame({"k": [7.0, 40.0, 80.0, 15.0], "p": [0.8, 0.2, 0.8, 0.2]})
        params = {"u": 16.0, "b": 0.85, "tc": 0.55, "td": 1.2}
        interpolated = compare.train_curve("D", rows, "YTDJ")(**params)
        direct = compare.mixed("D", rows, "YTDJ", **params)
        self.assertAlmostEqual(direct[0], 3.6 * 7.0 * 16.0)
        np.testing.assert_allclose(interpolated, direct, atol=0.05, rtol=0)

    def test_sign_test_counts_seeds_and_discards_ties(self):
        self.assertTrue(set(compare.TRAIN).isdisjoint(compare.TEST))
        # Six wins and one tie for D against every alternative. The many rows
        # within each seed must contribute just one sign to the test.
        seeds = np.repeat(compare.TEST[:7], 4 * 11 * 162)
        rows = pd.DataFrame({"seed": seeds, "q": 100.0, "D": 100.0})
        for name in compare.ALL[:-1]:
            rows[name] = np.where(seeds == seeds[-1], 100.0, 101.0)
        _, tests = compare.paired(rows)
        self.assertTrue(tests["n"].eq(6).all())
        self.assertTrue(tests["D_lower"].eq(6).all())
        np.testing.assert_allclose(tests["p_exact"], 2 / 2**6)
        np.testing.assert_allclose(tests["p_Holm"], 7 * 2 / 2**6)
