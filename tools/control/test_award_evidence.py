"""Synthetic tests only: no simulated result represents a physical robot trial."""
import csv
import tempfile
import unittest
from pathlib import Path
from award_evidence import log_metrics, report, wilson


class EvidenceTests(unittest.TestCase):
    def write_rows(self, path, rows):
        with path.open('w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerows(rows)

    def log(self, path, step_error=2):
        self.write_rows(path, [
            ['time_s','turret_target_deg','turret_angle_deg','vision_fresh',
             'flywheel_target_ticks_s','flywheel_actual_ticks_s','flywheel_power','estimated_shots','battery_v'],
            [0,10,10-step_error,'false',2000,2000,.5,0,12],
            [.05,10,10-step_error,'false',2000,1800,.5,1,12],
            [.10,10,10-step_error,'true',2000,1970,.5,1,12],
            [.15,10,10-step_error,'true',2000,1990,.5,1,12],
            [.20,10,10-step_error,'true',2000,2000,.5,1,12]])

    def test_recovery_and_error(self):
        with tempfile.TemporaryDirectory() as d:
            file = Path(d)/'a.csv'; self.log(file)
            m = log_metrics(file)
            self.assertEqual(m['turret_abs_deg']['mean'],2)
            self.assertEqual(m['stale_vision_abs_deg']['n'],2)
            self.assertAlmostEqual(m['estimated_recovery_s']['mean'],.15)
            self.assertEqual(m['censored_recoveries'],0)

    def test_independent_scores_and_grouping(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d); self.log(root/'a.csv');self.log(root/'b.csv',1)
            self.write_rows(root/'trials.csv',[
                ['trial_id','condition','scenario','log','attempts','makes','parked'],
                ['A','baseline','stationary','a.csv',3,1,1],
                ['B','improved','stationary','b.csv',3,2,1]])
            s=report(root/'trials.csv')['scenarios']['stationary']
            self.assertAlmostEqual(s['improved']['shot_rate'],2/3)
            self.assertEqual(s['baseline']['actual_makes'],1)
            self.assertEqual(s['improved']['trial_mean_metrics']['turret_abs_deg']['mean'],1)

    def test_duplicated_log_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);self.log(root/'a.csv')
            self.write_rows(root/'trials.csv',[
                ['trial_id','condition','scenario','log','attempts','makes','parked'],
                ['A','baseline','stationary','a.csv','','',''],
                ['B','improved','stationary','a.csv','','','']])
            with self.assertRaises(ValueError):report(root/'trials.csv')

    def test_no_attempts(self):
        self.assertIsNone(wilson(0,0))
        a,b=wilson(0,10)
        self.assertAlmostEqual(a,0); self.assertGreater(b,0)


if __name__ == '__main__':
    unittest.main()
