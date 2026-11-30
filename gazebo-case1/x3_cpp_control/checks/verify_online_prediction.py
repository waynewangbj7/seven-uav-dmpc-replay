"""Check coverage and numerical agreement of a two-aircraft online prediction audit."""

import argparse
import csv
import math
from pathlib import Path
from time import monotonic, sleep


ERROR_FIELDS = ("x_error_m", "y_error_m", "speed_error_m_s", "yaw_error_rad")


def read_rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("flight", type=Path)
    parser.add_argument("prediction", type=Path)
    parser.add_argument("--require-native", action="store_true")
    args = parser.parse_args()
    accepted = [row for row in read_rows(args.flight) if row["control_source"] == "dmpc"]
    expected = len(accepted)
    if not expected:
        raise SystemExit("No accepted DMPC cycles in the flight log")
    if args.require_native and not all(row.get("leader_prediction_source") == "cpp" for row in accepted):
        raise SystemExit("C++ leader prediction was not active for all accepted DMPC cycles")

    deadline = monotonic() + 1.0
    rows = read_rows(args.prediction)
    while len(rows) < expected and monotonic() < deadline:
        sleep(0.05)
        rows = read_rows(args.prediction)

    if [int(row["cycle"]) for row in rows] != list(range(1, expected + 1)):
        raise SystemExit(f"Prediction coverage failed: expected cycles 1–{expected}, got {len(rows)} rows")
    for field in ERROR_FIELDS:
        errors = [float(row[field]) for row in rows]
        if not all(math.isfinite(error) and 0 <= error < 1e-9 for error in errors):
            raise SystemExit(f"Prediction mismatch: {field}, max={max(errors):.3e}")
        print(f"{field}: max={max(errors):.3e}")
    print(f"PASS online prediction: {expected}/{expected} accepted cycles, two aircraft per cycle")
    if args.require_native:
        print(f"PASS C++ leader path active: {expected}/{expected} accepted cycles")


if __name__ == "__main__":
    main()
