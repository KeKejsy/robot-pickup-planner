"""Run with python -m unittest discover -s tests -p test_comparisons.py from the project root."""

import shutil
import tempfile
import unittest
from pathlib import Path

import numpy as np
import pandas as pd

from scripts.analyze_comparisons import analyze, statistics


TABLES = Path(__file__).resolve().parents[1] / "results" / "comparisons"


class ComparisonTests(unittest.TestCase):
    def test_sample_sd_and_student_interval(self):
        result = statistics(pd.Series([1, 2, 3, 4, 5, np.nan]))
        self.assertEqual((result["valid"], result["total"]), (5, 6))
        self.assertAlmostEqual(result["mean"], 3)
        self.assertAlmostEqual(result["sample_sd"], np.sqrt(2.5))
        self.assertAlmostEqual(result["ci95_low"], 1.03675684)
        self.assertAlmostEqual(result["ci95_high"], 4.96324316)
        self.assertTrue(np.isnan(statistics(pd.Series([7]))["ci95_low"]))

    def test_checked_in_summary_is_reproducible(self):
        actual = analyze(TABLES)
        expected = pd.read_csv(TABLES / "summary.csv")
        pd.testing.assert_frame_equal(actual, expected, rtol=1e-9, atol=1e-8)

    def test_reject_late_checkpoint(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            shutil.copyfile(TABLES / "seeds.csv", path / "seeds.csv")
            budgets = pd.read_csv(TABLES / "budgets.csv", comment="#")
            budgets.loc[0, "observed_ms"] = budgets.loc[0, "budget_ms"] + 1
            budgets.to_csv(path / "budgets.csv", index=False)
            with self.assertRaisesRegex(ValueError, "Post-deadline"):
                analyze(path)

    def test_reject_duplicate_seeds(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            runs = pd.read_csv(TABLES / "seeds.csv", comment="#")
            runs.iloc[1] = runs.iloc[0]
            runs.to_csv(path / "seeds.csv", index=False)
            with self.assertRaisesRegex(ValueError, "duplicate"):
                analyze(path)


if __name__ == "__main__":
    unittest.main()
