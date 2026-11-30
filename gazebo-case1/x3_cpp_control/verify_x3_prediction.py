"""Compare the C++ low-speed model with the existing X3 CasADi predictor."""

import argparse
from io import StringIO
from pathlib import Path
import subprocess
import sys

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from x3_dmpc import CasadiBackend, N


def solver_cases(backend):
    leader = np.array([0.85, -0.01, 0.28, 0.04])
    goal = np.tile([2.0, 0.0], (N, 1))
    warm_start = np.zeros((N, 2))
    commands, leader_path, status, _ = backend.solve(leader, goal, warm_start, 0.30)
    if commands is None:
        raise RuntimeError(f"leader solve failed: {status}")

    follower = np.array([0.80, 2.01, 0.27, -0.02])
    targets = leader_path[1:, :2] + [0.0, 2.0]
    follower_commands, _, status, _ = backend.solve(follower, targets, warm_start, 0.40)
    if follower_commands is None:
        raise RuntimeError(f"follower solve failed: {status}")
    return [("leader optimized plan", leader, commands),
            ("follower optimized plan", follower, follower_commands)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("--native-library", type=Path)
    options = parser.parse_args()
    executable = str(options.executable.resolve())
    native = None
    if options.native_library:
        from x3_native_prediction import NativePrediction

        native = NativePrediction(options.native_library)

    backend = CasadiBackend()
    cases = [
        ("hover", [0, 0, 0, 0], np.zeros((N, 2))),
        ("steady forward", [0, 0, 0.30, 0], np.tile([0.30, 0], (N, 1))),
        ("accelerate from rest", [0, 0, 0, 0], np.tile([0.40, 0], (N, 1))),
        ("brake to zero command", [1.80, 0, 0.30, 0], np.zeros((N, 2))),
        ("reverse", [1.90, 0, 0.10, 0], np.tile([-0.15, 0], (N, 1))),
        ("turn past positive pi", [1, 2, 0.28, np.pi - 0.02], np.tile([0.30, 0.50], (N, 1))),
        ("turn past negative pi", [1, 2, 0.28, -np.pi + 0.02], np.tile([0.30, -0.50], (N, 1))),
        ("varying commands", [1, 2, 0.10, 0.45],
         np.column_stack([np.linspace(-0.15, 0.40, N), np.linspace(0.50, -0.50, N)])),
        *solver_cases(backend),
    ]

    max_error = np.zeros(4)
    samples = 0
    for name, initial, commands in cases:
        expected = np.asarray(backend.predict(commands.T, initial)).T
        payload = " ".join(map(str, [*initial, *commands.ravel()]))
        result = subprocess.run([executable], input=payload, text=True, check=True,
                                capture_output=True)
        actual = np.loadtxt(StringIO(result.stdout), ndmin=2)
        if actual.shape != expected.shape:
            raise AssertionError(f"{name}: expected {expected.shape}, got {actual.shape}")
        error = np.max(np.abs(actual - expected), axis=0)
        if native is not None:
            error = np.maximum(error, np.max(np.abs(native(initial, commands) - expected), axis=0))
        if not np.all(error < 1e-9):
            raise AssertionError(f"{name}: max error [x, y, v, yaw] = {error}")
        if name == "brake to zero command":
            print(f"Braking after one 0.10 s step: v={actual[1, 2]:.6f} m/s, "
                  f"dx={actual[1, 0] - actual[0, 0]:.6f} m")
        max_error = np.maximum(max_error, error)
        samples += len(expected)
        print(f"PASS {name}: {len(expected)} states, max error={error.max():.3e}")

    print(f"PASS: {len(cases)} cases, {samples} states, threshold < 1e-9")
    if native is not None:
        print("Compared both the C++ check executable and the in-process C++ library")
    for name, error in zip(("x (m)", "y (m)", "speed (m/s)", "yaw (rad)"), max_error):
        print(f"  {name}: {error:.3e}")


if __name__ == "__main__":
    main()
