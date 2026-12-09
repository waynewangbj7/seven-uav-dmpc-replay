"""Compare a fixed Case 1 rollout crossing the yaw boundary in both directions."""

from io import StringIO
import json
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp

import numpy as np


HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parent))
from dmpc_core import DT, rollout, wrap_angle


def main(executable):
    fixture_text = (HERE / "wrap_case.json").read_text(encoding="utf-8")
    fixture = json.loads(fixture_text)
    if fixture["dt_s"] != DT:
        raise SystemExit("测试步长与 Python 模型不同")

    initial = np.array(fixture["initial_x_y_speed_yaw"], dtype=float)
    controls = np.array(fixture["controls_acceleration_yaw_rate"], dtype=float)
    reference = rollout(initial, controls)
    before = reference[:-1, 3]
    after = reference[1:, 3]
    forward = np.any((before > 3.0) & (after < -3.0))
    backward = np.any((before < -3.0) & (after > 3.0))
    if not (forward and backward):
        raise SystemExit("Python 参考轨迹必须跨过 +π 和 -π 各一次")

    fields = [*initial, len(controls), *controls.ravel()]
    result = subprocess.run(
        [executable],
        input=" ".join(format(value, ".17g") for value in fields),
        text=True,
        stdout=subprocess.PIPE,
        check=True,
    )
    actual = np.loadtxt(StringIO(result.stdout), ndmin=2)
    if actual.shape != reference.shape:
        raise SystemExit(f"轨迹尺寸不同，Python={reference.shape} C++={actual.shape}")

    artifacts = Path("wrap-results")
    artifacts.mkdir(exist_ok=True)
    run_dir = Path(mkdtemp(prefix="run-", dir=artifacts.resolve()))
    (run_dir / "input.json").write_text(fixture_text, encoding="utf-8")
    steps = np.arange(len(reference))
    for name, trajectory in (("python", reference), ("cpp", actual)):
        np.savetxt(
            run_dir / f"{name}.csv",
            np.column_stack((steps, steps * DT, trajectory)),
            delimiter=",",
            fmt="%.17g",
            header="step,time_s,x_m,y_m,v_m_s,yaw_rad",
            comments="",
        )

    difference = actual - reference
    difference[:, 3] = wrap_angle(difference[:, 3])
    error = np.abs(difference)
    tolerance = 1e-12
    failed = ~np.isfinite(error) | (error > tolerance)
    failed[:, 3] |= (actual[:, 3] < -np.pi) | (actual[:, 3] >= np.pi)
    fields = ("x (m)", "y (m)", "v (m/s)", "yaw (rad)")
    maxima = ", ".join(
        f"{name}={value:.3e}" for name, value in zip(fields, error.max(axis=0))
    )
    lines = [
        f"Python 航向 {reference[0, 3]:.6f} → {reference[1, 3]:.6f} → {reference[2, 3]:.6f} rad",
        f"跨界检查通过（双向），共 {len(reference)} 个状态点（含初值）",
        f"最大绝对差 {error.max():.3e}（阈值 {tolerance:.0e}）",
        f"各分量最大绝对差 {maxima}",
    ]
    failures = np.argwhere(failed)
    if failures.size:
        row, column = failures[0]
        lines.append(
            f"第一个越界点：第 {row} 步（t={row * DT:.2f} s），{fields[column]}，"
            f"Python={reference[row, column]:.17g}，C++={actual[row, column]:.17g}，"
            f"绝对差={error[row, column]:.3e}"
        )
    message = "\n".join(lines)
    (run_dir / "comparison.txt").write_text(message + "\n", encoding="utf-8")
    print(message)
    print(f"对照数据：{run_dir.relative_to(Path.cwd())}")
    return int(bool(failures.size))


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
