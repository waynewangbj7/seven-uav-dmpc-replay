"""Build the C++ model and compare it with the existing Python Case 1 model."""

from io import StringIO
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np


HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parent))
from dmpc_core import A_MAX, A_MIN, IDS, INITIAL, N, V_MAX, V_MIN, W_MAX, W_MIN, rollout


def main():
    rng = np.random.default_rng(1)
    controls = rng.uniform([A_MIN, W_MIN], [A_MAX, W_MAX], size=(len(IDS), N, 2))
    cases = list(zip(IDS, INITIAL, controls))
    cases.extend([
        ("speed minimum and negative yaw wrap", [0, 0, V_MIN, -np.pi + 0.01],
         [(A_MIN, W_MIN)] * N),
        ("speed maximum and positive yaw wrap", [0, 0, V_MAX, np.pi - 0.01],
         [(A_MAX, W_MAX)] * N),
        ("zero controls", INITIAL[0], []),
    ])

    max_error = np.zeros(4)
    samples = 0
    with TemporaryDirectory() as build:
        executable = Path(build) / "rollout_check"
        subprocess.run([
            "g++", "-std=c++17", "-Wall", "-Wextra", "-Wpedantic",
            str(HERE / "dynamics.cpp"), str(HERE / "rollout_check.cpp"),
            "-o", str(executable),
        ], check=True)

        for name, initial, sequence in cases:
            expected = rollout(np.asarray(initial, dtype=float), sequence)
            fields = [*initial, len(sequence), *np.asarray(sequence).ravel()]
            result = subprocess.run(
                [str(executable)], input=" ".join(map(str, fields)), text=True,
                capture_output=True, check=True,
            )
            actual = np.loadtxt(StringIO(result.stdout), ndmin=2)
            if actual.shape != expected.shape:
                raise AssertionError(f"{name}: expected {expected.shape}, got {actual.shape}")
            error = np.max(np.abs(actual - expected), axis=0)
            if not np.all(error < 1e-9):
                raise AssertionError(f"{name}: max absolute error [x, y, v, yaw] = {error}")
            max_error = np.maximum(max_error, error)
            samples += len(expected)

    print(f"PASS: {len(cases)} cases, {samples} states, threshold < 1e-9")
    for field, error in zip(("x (m)", "y (m)", "speed (m/s)", "yaw (rad)"), max_error):
        print(f"  {field}: {error:.3e}")


if __name__ == "__main__":
    main()
