"""減速度の解析 (calibration_analysis.analyze_decel / fit_decel) の試験."""
import math

import numpy as np

from robot_operation.calibration_analysis import analyze_decel, fit_decel


def _run(v0, decel, direction=1, dt=0.02):
    """t=0 まで v0 で進み, そこから decel [m/s^2] で止まる記録 ([t, x, y, yaw])."""
    rows, x, v = [], 0.0, v0
    for i in range(-25, 150):
        t = i * dt
        if t > 0:
            v = max(v - decel * dt, 0.0)
        rows.append([t, direction * x, 0.0, 0.0])
        x += v * dt
    return np.array(rows)


def test_decel_forward_and_backward():
    for direction in (1, -1):
        r = analyze_decel(_run(1.0, 2.0, direction), 0.0, direction)
        assert abs(r['speed0'] - 1.0) < 0.02
        assert abs(r['stop_distance'] - 0.25) < 0.03     # v^2 / 2a
        assert abs(r['decel'] - 2.0) < 0.25
        assert 0.35 < r['stop_time'] <= 0.5   # 最後の 1 cm は止まったとみなす


def test_brake_effective():
    def row(kind, thr, a):
        return {'kind': kind, 'throttle': thr, 'speed0': 0.8, 'decel': a,
                'response_time': 0.05}
    rows = [row('coast', 30, 0.8), row('coast', -30, 0.7),
            row('brake', 30, 3.0), row('brake', -30, 2.5)]
    d = fit_decel(rows)
    assert d['brake_effective'] is True
    assert math.isclose(d['coast']['forward_mps2'], 0.8)
    d = fit_decel([row('coast', 30, 0.8), row('brake', 30, 0.85)])
    assert d['brake_effective'] is False
    d = fit_decel([row('coast', 30, 0.8)])
    assert d['brake'] is None and d['brake_effective'] is None
