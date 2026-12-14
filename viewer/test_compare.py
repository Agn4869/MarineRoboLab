"""Regression checks for the offline comparison."""
import numpy as np

from compare import compare


def test_comparison():
    data = compare()
    assert [r['mode'] for r in data['runs']] == ['LOS', 'ALOS']
    for run in data['runs']:
        assert run['finished']
        rows = np.asarray(run['rows'])
        assert np.isfinite(rows).all()
        assert np.allclose(np.diff(rows[:, 0]), 0.05)
        assert np.isclose(run['rms'], np.sqrt(np.mean(rows[:, 3]**2)))
