# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Lightweight named-signal history for inspecting simulation internals."""

from copy import deepcopy

import numpy as np


class SignalTrace:
    """Record and retrieve named intermediate signals by simulation step."""

    def __init__(self):
        """Create an empty signal collection."""
        self._signals = {}

    @property
    def names(self):
        """Return recorded signal names in insertion order."""
        return tuple(self._signals)

    def record(self, **signals):
        """Append one sample for every supplied named signal."""
        if not signals:
            raise ValueError('at least one signal must be supplied')

        for name, value in signals.items():
            if not name or not isinstance(name, str):
                raise ValueError('signal names must be non-empty strings')
            self._signals.setdefault(name, []).append(
                self._copy_value(value)
            )

    def series(self, name):
        """Return one recorded signal as a NumPy array when possible."""
        if name not in self._signals:
            available = ', '.join(self.names)
            raise KeyError(
                f'unknown signal {name!r}; available: {available}'
            )
        values = self._signals[name]
        try:
            return np.asarray(values)
        except (TypeError, ValueError):
            return tuple(deepcopy(values))

    def as_dict(self):
        """Return every recorded series in a new dictionary."""
        return {
            name: self.series(name)
            for name in self.names
        }

    @staticmethod
    def _copy_value(value):
        if isinstance(value, np.ndarray):
            return value.copy()
        return deepcopy(value)
