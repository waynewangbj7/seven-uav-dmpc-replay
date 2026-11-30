"""Call a C++ rollout through its fixed-size C interface."""

import ctypes
from pathlib import Path

import numpy as np

from x3_dmpc import N


class NativePrediction:
    def __init__(self, library_path, *, horizon=N, symbol="x3_prediction_rollout"):
        self.horizon = horizon
        self.calls = 0
        self.library = ctypes.CDLL(str(Path(library_path).resolve()))
        self.rollout = getattr(self.library, symbol)
        array = np.ctypeslib.ndpointer
        self.rollout.argtypes = (
            array(dtype=np.float64, shape=(4,), flags=("C_CONTIGUOUS", "ALIGNED")),
            array(dtype=np.float64, shape=(horizon, 2), flags=("C_CONTIGUOUS", "ALIGNED")),
            ctypes.c_size_t,
            array(dtype=np.float64, shape=(horizon + 1, 4),
                  flags=("C_CONTIGUOUS", "ALIGNED", "WRITEABLE")),
        )
        self.rollout.restype = ctypes.c_int

    def __call__(self, initial, controls):
        state = np.require(initial, dtype=np.float64, requirements=("C", "A"))
        sequence = np.require(controls, dtype=np.float64, requirements=("C", "A"))
        path = np.empty((self.horizon + 1, 4), dtype=np.float64)
        if self.rollout(state, sequence, self.horizon, path) != 0 or not np.isfinite(path).all():
            raise RuntimeError("C++ prediction returned an invalid trajectory")
        self.calls += 1
        return path
