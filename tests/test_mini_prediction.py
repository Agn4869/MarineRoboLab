"""Test window alignment and recursion without training."""
import numpy as np
import pytest

pytest.importorskip("torch")
from marinerobolab.tasks.asv.path_following import prediction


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


def test_sequence_mpc_constraints_and_reset():
    from marinerobolab.tasks.asv.path_following.sequence import SequenceMPC, project, LIMIT, SLEW

    plans = project(np.array([[1, -1, -1], [-1, 1, 1]]), .34)
    assert np.max(np.abs(plans)) <= LIMIT
    assert np.max(np.abs(np.diff(plans, prepend=.34, axis=1))) <= SLEW + 1e-12

    def model(batch):
        return np.column_stack([np.zeros(len(batch)), batch[:, -1, 2]*.001])

    with pytest.raises(ValueError):
        SequenceMPC(model, horizon=2, moves=3)
    ctrl = SequenceMPC(model)
    s = dict(sway=0., rate=0., rudder=0., target_rate=.015)
    ctrl.reset()
    first = ctrl.update(s, .1)
    assert 0 < first <= SLEW
    ctrl.reset()
    assert first == ctrl.update(s, .1)


def test_sequence_holds_last_move_without_changing_history():
    from marinerobolab.tasks.asv.path_following.sequence import SequenceMPC

    seen = []

    def model(batch):
        seen.append(batch[0, -1, 2])
        return np.array([[0., .01]])

    ctrl = SequenceMPC(model, moves=2, horizon=4, move_weight=0.)
    ctrl.reset()
    cost = ctrl.cost(np.array([[.01, .02]]), np.zeros(2), 0., 0.)
    assert seen[0] != seen[1]
    assert seen[1:] == [seen[1]] * 3
    assert cost[0] == pytest.approx(.00075)
    assert not ctrl.past.any()
