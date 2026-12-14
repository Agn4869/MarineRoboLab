"""Test window alignment and recursion without training."""
import numpy as np
import pytest

pytest.importorskip("torch")
import mini_prediction as prediction


def test_minimal_window():
    n = prediction.WINDOW + prediction.HORIZON - 1
    commands = np.column_stack([np.arange(n), np.ones(n)])
    states = np.column_stack([np.zeros(n + 1), np.arange(n + 1)])
    seen = []

    def increment(batch):
        seen.append(batch[0, :, 1].copy())
        return np.array([[0, 1]])

    assert prediction.evaluate({"step": increment}, states, commands) == {"step": 0}
    for i in range(prediction.HORIZON):
        np.testing.assert_array_equal(seen[i], np.arange(prediction.WINDOW) + i)
    with pytest.raises(ValueError):
        prediction.evaluate({}, states[:-1], commands[:-1])
