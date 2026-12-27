"""Evaluate optional extension in isolation via check_drop62 and Preview62."""
from unittest.mock import patch
from drive6_runtime import ImpactDrive
from descent62 import extend_drop
import check_drop62 as test
import sys


def run(job):
    with patch.object(ImpactDrive, 'landing_correction', extend_drop, create=True):
        return original(job)


original = test.run

if __name__ == '__main__':
    # Fixed holdout timings never used in the pulse sweep. Both model paths
    # stay relative to the project so the report can be reproduced.
    if '--holdout' in sys.argv:
        sys.argv.remove('--holdout')
        test.APPROACHES = [(43861+i, n, i % 2 == 1) for i, n in enumerate((77,98,44,68,103,59,127,17))]
        all_cases = test.cases
        test.cases = lambda: (c for c in all_cases() if c['drop_cm'] == 30)
    if '--reference' in sys.argv:
        sys.argv.remove('--reference')
    else:
        test.run = run
    test.main()
